/* ---------------------------------------------------------------------------
  Репозиторий: https://github.com/isemaster/EM4100writer
  Файл: marine1/marine1.ino — записать номер в болванку T5577 (EM-Marine, 125 кГц)

  СОСТОЯНИЕ: проверено на железе (ноябрь 2026) — чтение карты своим полем
  с 3 см, запись в две болванки T5577 с Озона, обе открывают шлагбаум.
  После этой проверки код не менялся: правки только в комментариях.

  Сборка: Arduino IDE, плата Arduino Mega 2560, монитор порта 115200.
  Рядом с этим файлом должен лежать em4100_codec.h.
  Полное описание, логи, пороги и протокол записи — marine1/README.md

  --------------------------------------------------------------------------- */

/*
  ============================================================================
  marine1.ino — записать номер в болванку T5577 / EM-Marine и проверить

  Arduino Mega 2560. Старт по Reset. Монитор порта 115200.

  КАК РАБОТАЕТ
    1) в начале скетча задан номер CARD_NUM_TEXT;
    2) диод медленно мигает (1 Гц) — прибор держит поле и ждёт болванку;
    3) приложили карту — прибор читает её номер;
    4) номер совпал с заданным — диод начинает мигать часто (5 Гц);
    5) номер другой — прибор пишет заданный номер в болванку, перечитывает
       и, если записалось, мигает часто. Не записалось — снова медленно
       и в порт пишется, почему.

  ЖЕЛЕЗО (как в приборе, перепаивать ничего не надо)
      D11 --[220 Ом]-- узел ТАНКА -- провод -- A0
      узел ТАНКА --- L1 (~30..46 мкГн, катушка на пробке) --- +3.3 В
      узел ТАНКА --- C1 --- +3.3 В          (C1 параллельно L1)
      D13 --- светодиод на плате

  ВАЖНО ПРО РЕЗОНАНС: поле на 125 кГц будет сильным только если контур
  настроен на 125 кГц. Скан показал 176.6 кГц при 30 нФ, то есть контур
  расстроен (нужно ~60 нФ). Ёмкость подбирается по частоте сканером, а не
  по расчёту. Чтению это не мешает, записи уменьшает запас: на двух
  болванках запись прошла, но не с первой попытки.

  ЧИП: T5577 / T5557 (перезаписываемая болванка). Одноразовые EM4100
  (OTP) не пишутся — прибор честно скажет, что не вышло.
  ============================================================================
*/

#include "em4100_codec.h"
#include <EEPROM.h>

/* ---------------- НОМЕР, КОТОРЫЙ ДОЛЖЕН БЫТЬ В БОЛВАНКЕ ---------------- */
/* Форматы:  "50,39832"   — как печатает прибор (3.5)
             "3316632"    — десятичное число (до 12 цифр)
             "h329B98"    — шестнадцатеричное                             */
#define CARD_NUM_TEXT "050,39832"
/* Номер пишется так, как он напечатан на карточке. Но в карте лежит 40 бит:
   у ключа сверху ещё 0x4B00, и копия без этих бит для считывателя — другой
   ключ. Поэтому прибор снимает полный номер с самой карты (когда она
   совпала с шапкой) и запоминает его в EEPROM. Пишет в болванку он уже
   полный номер. Ничего вводить руками не нужно. */
/* ----------------------------------------------------------------------- */

#define COIL_PIN    11        /* D11 = PB5 = OC1A, поле 125 кГц */
#define LED_PIN     13        /* D13 = PB7 */
#define LED_BIT      7
#define SENSE_PIN   A0

#define FIELD_TOP    127u     /* ICR1: 16 МГц / 128 = 125.000 кГц */
#define FIELD_DUTY    63u     /* OCR1A: скважность ~50 % */

#define TOP_T5557    0x00148040UL   /* конфиг блока 0: EM4100, Manchester, RF/64 */
#define CFG_BLOCK        0

/* тайминги записи, в периодах несущей (Tc = 8 мкс) по даташиту ATA5577C:
   Sgap 8..50, Wgap 8..20, "0" 16..32 (номинал 24), "1" 48..64 (номинал 56) */
#define WR_START_GAP   240u   /* 30 Tc */
#define WR_GAP         152u   /* 19 Tc */
#define WR_ON_0        192u   /* 24 Tc */
#define WR_ON_1        432u   /* 54 Tc */
#define WR_PROG_MS       6    /* пауза на запись блока (даташит: 5.6 мс) */

/* Обнаружение: кадр ищет декодер в окне чтения (как в marine), а уровень поля
   нужен только для молчащей болванки T5577 — она не модулирует. */
#define AMP_TAU          4u   /* сглаживание уровня поля, окон чтения */
#define BASE_WINS        8u   /* сколько окон копим опору при включении */
#define BLANK_PCT        8u   /* просадка, по которой вижу молчащую болванку */
#define BLANK_WINS       2u   /* столько окон подряд, чтобы поверить */
#define QUIET_WINS       3u   /* окон без кадра: карту убрали */

#define READ_MS        600u   /* окно чтения за один заход */
#define VERIFY_MS     1200u
#define RETRY_MS      2000u
#define LED_WAIT_US  500000UL /* медленно: 1 Гц */
#define LED_OK_US    100000UL /* часто: 5 Гц */

enum { ST_WAIT = 0, ST_OK = 1, ST_READ = 2 };

static uint64_t target;              /* номер из CARD_NUM_TEXT */
static uint64_t idMask = 0xFFFFFFFFFFULL;  /* сколько бит номера сравнивать */
static uint64_t writeNum;            /* что именно пишем в болванку */
static uint64_t fullId;              /* полный 40-битный номер карты-образца */
static uint8_t  fullValid;           /* 1 = в EEPROM лежит полный номер */

#define EEP_MAGIC 0x314Du             /* "M1" — своя область, чужие данные не читаем */
static uint8_t  state = ST_WAIT;
static uint8_t  blocked;             /* карта не приняла запись — ждём, пока уберут */
static uint64_t seenId;              /* что прочитали в последний раз */
static uint8_t  writeFail;           /* сколько раз подряд не вышло */
static uint64_t readShownId;         /* какой номер показан в режиме чтения */
static uint32_t lastLogT;

/* ------------------------------- светодиод ------------------------------ */
static uint8_t ledOn;

static inline void ledWrite(uint8_t on) {
  if (on) PORTB |= (uint8_t)(1 << LED_BIT);
  else    PORTB &= (uint8_t)~(1 << LED_BIT);
  ledOn = on;
}

static uint32_t ledT;

static uint8_t idMatch(uint64_t id);   /* сравнение номера, ниже */

/* Мигание диода: 1 Гц в ожидании, 5 Гц — когда в карте нужный номер. */
static void ledTick(void) {
  uint32_t now = micros();
  uint32_t half = (state == ST_READ && idMatch(readShownId)) ? LED_OK_US
                                                            : LED_WAIT_US;
  if ((uint32_t)(now - ledT) >= half) {
    ledT = now;
    ledWrite((uint8_t)(ledOn ^ 1));
  }
}

/* пауза, во время которой диод продолжает мигать */
static void waitLed(uint32_t ms) {
  uint32_t t0 = millis();
  while ((uint32_t)(millis() - t0) < ms) ledTick();
}

/* ------------------------------ поле 125 кГц ---------------------------- */
static void fieldInit(void) {
  pinMode(COIL_PIN, OUTPUT);
  digitalWrite(COIL_PIN, LOW);
  TCCR1B = 0;
  TCCR1A = (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);
  ICR1   = FIELD_TOP;
  OCR1A  = FIELD_DUTY;
  OCR1B  = 20;
  TCNT1  = 0;
}

static inline void fieldOn(void) {
  TCCR1A |= (uint8_t)(1 << COM1A1);           /* меандр на D11 */
}

static inline void fieldOff(void) {
  TCCR1A &= (uint8_t)~(1 << COM1A1);
  PORTB  &= (uint8_t)~(1 << PB5);             /* нога в 0: контур демпфирован */
}

static inline uint8_t fieldIsOn(void) {
  return (TCCR1A & (1 << COM1A1)) ? 1 : 0;
}

/* -------------------------------- АЦП ------------------------------------
   Чтение взято из рабочей marine.ino БЕЗ ИЗМЕНЕНИЙ: те же регистры АЦП,
   та же калибровка фазы выборки, то же АРУ перед декодером и тот же порядок
   разбора кольцевого буфера. Здесь намеренно ничего своего нет. */
static volatile uint16_t ringBuf[256];
static volatile uint8_t  ringHead, ringTail;
static volatile uint16_t ringOvf;
static volatile uint32_t adcIsrCnt;

static uint8_t  adcPhase = 14;      /* фаза выборки для чтения, как в marine.ino */
static uint16_t readTop  = 127;     /* период: 16 МГц/128 = 125 кГц */
static int32_t  adcBase;            /* средний уровень, Q7 */
static uint8_t  adcBaseInit;
static uint8_t  adcFound;
static uint16_t adcZeroHits;
static uint16_t adcRawLast;

static uint16_t fieldDc;            /* узел при выключенном поле */
static uint16_t calVal;             /* отсчёт в выбранной фазе без карты */
static uint16_t baseAmp;            /* амплитуда поля без карты */
static uint16_t rdMin, rdMax;       /* крайние отсчёты за окно чтения */
static uint16_t rdMod;              /* размах за окно = глубина модуляции */
static uint32_t rdSum;              /* сумма и число отсчётов окна */
static uint16_t rdCnt;
static uint16_t rdAvg;              /* средний уровень поля в окне */

/* Минималистичное прерывание (~1.5 мкс): только забрать отсчёт в буфер */
ISR(ADC_vect) {
  uint16_t raw = ADC;
  TIFR1 = (1 << OCF1B);
  adcIsrCnt++;
  uint8_t next = (uint8_t)(ringHead + 1);
  if (next != ringTail) {
    ringBuf[ringHead] = raw;
    ringHead = next;
  } else {
    ringOvf++;
  }
}

/* Калибровка фазы — копия из marine.ino: берём фазу, где сигнал дальше
   всего от нуля. Минимум, если он не упирается в 0, иначе максимум. */
static void adcCalibPhase(void) {
  uint16_t ph, minPh = 0, maxPh = 0;
  uint16_t minV = 1023, maxV = 0;

  ADCSRA &= (uint8_t)~(1 << ADIE);

  for (ph = 0; ph <= readTop; ph += 2) {
    uint32_t sum = 0;
    uint8_t  k;
    OCR1B = ph;
    ADCSRA |= (1 << ADIF);

    for (k = 0; k < 10; k++) {
      uint16_t guard = 4000;
      TIFR1 = (1 << OCF1B);
      while (!(ADCSRA & (1 << ADIF)) && --guard) ;
      uint16_t val = ADC;
      ADCSRA |= (1 << ADIF);
      if (k >= 2) sum += val;
    }

    uint16_t avg = (uint16_t)(sum >> 3);
    if (avg < minV) { minV = avg; minPh = ph; }
    if (avg > maxV) { maxV = avg; maxPh = ph; }
  }

  if (minV > 20 && (uint16_t)(minV + maxV) > 700) {
    adcPhase = (uint8_t)minPh;
    calVal   = minV;
  } else {
    adcPhase = (uint8_t)maxPh;
    calVal   = maxV;
  }
  OCR1B = adcPhase;

  /* Зонд меряем в ТОЙ ЖЕ фазе, что чтение.
     Соблазн взять фазу с наибольшим отклонением (там амплитуда 148 против 102)
     на этом железе не сработал: на такой фазе выборка не стоит на месте,
     стенд печатал размах 256 при пустой катушке (полный размах синуса), и
     средний уровень уезжал вместе с ним — детект по просадке перестал видеть
     карту. Фаза чтения проверена калибровкой: min 566 / max 820, размах на
     пустой катушке 0..5 — она стабильна. */

  Serial.print(F("[КАЛИБРОВКА] фаза="));
  Serial.print(adcPhase);
  Serial.print('/');
  Serial.print(readTop + 1);
  Serial.print(F(" | A0 min="));
  Serial.print(minV);
  Serial.print(F(" max="));
  Serial.print(maxV);
  Serial.print(F(" размах="));
  Serial.println(maxV > minV ? (uint16_t)(maxV - minV) : 0);
}

static void adcStop(void) {
  cli();
  ADCSRA = 0;
  DIDR0 &= (uint8_t)~(1 << ADC0D);
  sei();
}

/* Пуск АЦП — как readStart() в marine.ino: автотриггер по Timer1 COMPB,
   делитель /64, своя несущая 125 кГц уже идёт на D11. */
static void adcRun(uint8_t ph) {
  noInterrupts();
  ringHead = 0; ringTail = 0; ringOvf = 0;
  adcFound = 0; adcZeroHits = 0;
  adcBaseInit = 0; adcIsrCnt = 0;

  DIDR0  |= (1 << ADC0D);
  ADMUX   = (1 << REFS0);
  ADCSRB  = 5;
  OCR1B   = ph;
  ADCSRA  = (1 << ADEN) | (1 << ADATE) | (1 << ADPS2) | (1 << ADPS1);
  TIFR1   = (1 << OCF1B);
  ADCSRA |= (1 << ADIF);
  ADCSRA |= (1 << ADIE);
  interrupts();
}

/* АРУ — ровно как в marine.ino (средняя Q7, diff<<2, сдвиг в 128) */
static uint8_t agcStep(uint16_t raw) {
  int16_t base, diff, out;

  if (!adcBaseInit) {
    adcBase = (int32_t)raw << 7;
    adcBaseInit = 1;
  }
  base = (int16_t)(adcBase >> 7);
  diff = (int16_t)raw - base;
  adcBase += diff;                  /* постоянная времени ~8.2 мс */

  out = 128 + (diff << 2);
  if (out < 0) out = 0;
  else if (out > 255) out = 255;
  return (uint8_t)out;
}

/* --------------------- окно чтения: как в marine ------------------------
   Поле не выключается: оно держится включённым, и карту ищет сам декодер —
   ровно тот приём, что в marine.ino. Отсюда и те же три сантиметра: читалка
   ловит модуляцию несущей, а не гадает по уровню поля.
   Уровень поля остаётся за одним делом: болванка T5577 без конфига EM4100
   не модулирует, кадра нет — её видно только по просадке контура. */
static uint16_t ampWin;       /* амплитуда поля в последнем окне чтения */
static uint16_t ampFast;      /* она же, сглаженная: биение контура гасится */
static uint16_t ampMinB, ampMaxB;
static uint8_t  baseWins;     /* сколько окон набрано в опору */
static uint8_t  quietWin;     /* окон подряд без кадра */
static uint8_t  blankRun;     /* окон подряд «контур нагружен, кадра нет» */
static uint8_t  cardSeen;     /* карта на катушке */
static uint64_t shownId;      /* что печатали последним */
static uint32_t readShownT;   /* когда показан номер */

/* Амплитуда поля: насколько узел ушёл от своего уровня без поля. */
static uint16_t ampAt(uint16_t level) {
  return (level > fieldDc) ? (uint16_t)(level - fieldDc)
                           : (uint16_t)(fieldDc - level);
}

/* Уровень и размах поля в фазе зонда.
   Отсчёты забираем САМИ, ровно как калибровка фазы: автозапуск по Timer1
   выставлен, но читаем ADC прямо из регистра, без кольца и без прерывания.
   Так выборка стоит в одной фазе. Через кольцо с прерыванием на этом железе
   выходил размах 208..256 при ПУСТОЙ катушке — то есть половина отсчётов
   попадала в противофазу, средний уровень съезжал к узлу без поля, и карта
   не видна ни по просадке (0 %), ни по размаху (опора уже 208). Калибровка в
   то же время даёт чистые 568..820 — потому что читает ADIF, а не кольцо. */

/* Сколько процентов поля съедает то, что лежит на катушке */
static uint8_t dropPct(uint16_t amp) {
  if (!baseAmp || amp >= baseAmp) return 0;
  return (uint8_t)(((uint32_t)(baseAmp - amp) * 100UL) / baseAmp);
}


/* Редкая строка «жду» — раз в 10 с, чтобы монитор не забивался */

/* Окно чтения: разбор кольца + АРУ + декодер, порядок как в marine.ino */
static uint8_t readCard(uint64_t *id, uint16_t ms) {
  em_decoder d;
  uint32_t   t0;
  uint16_t   tick = 0;

  em_dec_init(&d);
  rdMin = 1023; rdMax = 0; rdMod = 0; rdSum = 0; rdCnt = 0;
  adcRun(adcPhase);

  t0 = millis();
  while ((uint32_t)(millis() - t0) < ms) {
    while (ringTail != ringHead && !adcFound) {
      uint16_t raw = ringBuf[ringTail];
      uint8_t  v;
      uint64_t got = 0;
      ringTail++;
      if ((++tick & 255) == 0) ledTick();     /* диод мигает и при чтении */

      adcRawLast = raw;
      if (raw < rdMin) rdMin = raw;
      if (raw > rdMax) rdMax = raw;
      rdSum += raw;
      rdCnt++;

      v = agcStep(raw);

      if (em_dec_feed(&d, v, &got)) {
        if (got == 0) adcZeroHits++;
        else { *id = got; adcFound = 1; break; }
      }
    }
    if (adcFound) break;
  }

  adcStop();
  rdMod = (uint16_t)(rdMax > rdMin ? (uint16_t)(rdMax - rdMin) : 0);
  rdAvg = rdCnt ? (uint16_t)(rdSum / rdCnt) : 0;
  return adcFound;
}

/* ----------------------------- режим чтения ------------------------------
   После решения (совпало / записали / отказались) прибор остаётся читать
   карту и печатать, что в ней лежит, — чтобы результат был виден глазами.
   Выход из режима: три окна подряд без кадра (карту убрали). */
static void printNum(uint64_t id);
static void printHex(uint64_t v, uint8_t digits);



/* -------------------------------- запись -------------------------------- */
/* Гэп = выключить поле. Бит кодируется временем ПЕРЕД гэпом (даташит:
   фиксированная длина бита, "0" = 24 Tc, "1" = 56 Tc между гэпами). */
static void wrGap(uint16_t us) {
  fieldOff();
  delayMicroseconds(us);
  fieldOn();
}

static void wrBit(uint8_t b) {
  delayMicroseconds(b ? WR_ON_1 : WR_ON_0);
  wrGap(WR_GAP);
}

static void wrBits(uint32_t v, uint8_t n) {
  while (n--) wrBit((uint8_t)((v >> n) & 1u));
}

/* команда "стандартная запись": опкод 10 (страница 0), lock=0, 32 бита, 3 адреса */
static void wrBlock(uint8_t addr, uint32_t data32) {
  wrGap(WR_START_GAP);
  wrBit(1); wrBit(0);                 /* опкод "10" */
  wrBit(0);                           /* lock bit */
  wrBits(data32, 32);                 /* данные, старший бит первым */
  wrBit((uint8_t)((addr >> 2) & 1u));
  wrBit((uint8_t)((addr >> 1) & 1u));
  wrBit((uint8_t)(addr & 1u));
  delay(WR_PROG_MS);                  /* поле не выключаем - карта пишет */
}

static void wrReset(void) {
  wrGap(WR_START_GAP);
  wrBit(0); wrBit(0);                 /* опкод "00" - сброс */
  delay(4);
}

/* 64-битный кадр EM4100 из 40-битного номера */
static void frameOf(uint64_t id, uint32_t *hi, uint32_t *lo) {
  uint8_t p[EM_PACKET_BITS], i;
  uint32_t h = 0, l = 0;

  em_build_packet(id, p);
  for (i = 0; i < 32; i++) h = (h << 1) | (p[i] ? 1u : 0u);
  for (i = 32; i < 64; i++) l = (l << 1) | (p[i] ? 1u : 0u);
  *hi = h; *lo = l;
}

/* ------------------------- запись + проверка чтением --------------------- */

static uint8_t  verifyGot;     /* 1 = после записи карта прочиталась */
static uint64_t verifySeen;    /* что именно прочиталось после записи */

/* Полный номер карты-образца в EEPROM: 2 байта метки + 8 байт номера.
   Читаем только если метка на месте и младшие биты совпадают с шапкой —
   иначе после смены CARD_NUM_TEXT прибор писал бы старый номер. */
static void eepLoad(void) {
  uint16_t magic = 0;
  uint64_t v = 0;

  EEPROM.get(0, magic);
  EEPROM.get(2, v);
  if (magic == EEP_MAGIC && v && (v & idMask) == (target & idMask) &&
      v <= 0xFFFFFFFFFFULL) {
    fullId    = v;
    fullValid = 1;
  }
}

static void eepSave(void) {
  uint16_t magic = EEP_MAGIC;

  EEPROM.put(0, magic);
  EEPROM.put(2, fullId);
}

/* Совпадает ли прочитанный номер с номером из шапки.
   Сравниваем только те биты, которые заданы в шапке: если номер задан
   короткой формой (042,62599 — 24 бита), то старшие 16 бит карты не важны.
   Иначе настоящий ключ с номером 4B002AF487 на экране показывает (42,62599)
   и прибор считал его чужим — сравнивал все 40 бит с нулями сверху. */
static uint8_t idMatch(uint64_t id) {
  return (uint8_t)((id & idMask) == (target & idMask));
}

/* Перечитать карту после записи и сравнить с тем, что писали.
   Два окна, потому что одно может не попасть в кадр. 1 = номер совпал. */
static uint8_t verifyRead(void) {
  uint64_t id;

  verifyGot = 0;
  delay(15);                     /* карте нужно время закончить запись */

  if (readCard(&id, VERIFY_MS)) {
    verifyGot  = 1;
    verifySeen = id;
    seenId     = id;
    return (uint8_t)((id & 0xFFFFFFFFFFULL) == writeNum);
  }
  /* одно окно могло не попасть в кадр — даём второе, прежде чем говорить «нет» */
  if (readCard(&id, VERIFY_MS)) {
    verifyGot  = 1;
    verifySeen = id;
    seenId     = id;
    return (uint8_t)((id & 0xFFFFFFFFFFULL) == writeNum);
  }
  return 0;
}

/* Запись: блоки 1 и 2, затем проверка чтением. Не прошло — прописать
   конфиг блока 0 (EM4100, Manchester, RF/64) и повторить. 1 = записалось. */
static uint8_t writeTarget(void) {
  uint32_t hi, lo;

  frameOf(writeNum, &hi, &lo);
  Serial.print(F("[ЗАПИСЬ] блок 1 = 0x"));
  Serial.println(hi, HEX);
  Serial.print(F("[ЗАПИСЬ] блок 2 = 0x"));
  Serial.println(lo, HEX);

  if (fieldIsOn()) fieldOff();
  delay(3);
  fieldOn();
  delay(5);

  wrBlock(1, hi);
  wrBlock(2, lo);
  wrReset();
  delay(4);

  if (verifyRead()) return 1;

  /* Не прочиталось — значит болванка не в режиме EM4100 (или в конфиге
     стоит пароль/другая модуляция). Пробуем прописать конфиг блока 0. */
  Serial.println(F("[ЗАПИСЬ] проверка не прошла — прописываю конфиг блока 0"));
  adcStop();
  fieldOn();
  delay(3);
  wrBlock(CFG_BLOCK, TOP_T5557);
  wrReset();
  delay(4);

  fieldOn();
  delay(3);
  wrBlock(1, hi);
  wrBlock(2, lo);
  wrReset();
  delay(4);

  return verifyRead();
}

/* -------------------------------- номера -------------------------------- */
static void printHex(uint64_t v, uint8_t digits) {
  uint8_t i, st = 0;
  uint64_t d;
  for (i = 0; i < digits; i++) {
    d = (v >> ((uint8_t)(digits - 1 - i) * 4)) & 0x0F;
    if (d) st = 1;
    if (st || i == digits - 1) Serial.print((char)(d < 10 ? '0' + d : 'A' + (d - 10)));
  }
}

/* номер в форме 3.5, как на бирке ключа: (42,62599) */
static void printNum(uint64_t id) {
  Serial.print(F("("));
  Serial.print((uint32_t)((id >> 16) & 0xFF));
  Serial.print(',');
  Serial.print((uint32_t)(id & 0xFFFF));
  Serial.print(F(")"));
}

static void printCard(uint64_t id) {
  printNum(id);
  Serial.print(F(" hex "));
  printHex(id, 10);
  Serial.print(F(" dec "));
  Serial.println((uint32_t)id);
}

/* Разбор номера из CARD_NUM_TEXT: формы "3.5", десятичная и hex (h...).
   Возвращает 0, если строка не разобралась — тогда прибор встаёт с ошибкой. */
static uint8_t parseNum(const char *s, uint64_t *out) {
  uint64_t v = 0;
  uint8_t i = 0, n = 0, hi = 0, part = 0;

  while (s[i] == ' ') i++;
  if (s[i] == 'h' || s[i] == 'H') {
    i++;
    for (; s[i]; i++) {
      char c = s[i];
      uint8_t d;
      if (c >= '0' && c <= '9') d = (uint8_t)(c - '0');
      else if (c >= 'a' && c <= 'f') d = (uint8_t)(c - 'a' + 10);
      else if (c >= 'A' && c <= 'F') d = (uint8_t)(c - 'A' + 10);
      else if (c == ' ') break;
      else return 0;
      if (v > 0xFFFFFFFFFFULL / 16) return 0;
      v = (v << 4) | d;
      n++;
    }
    if (!n || v > 0xFFFFFFFFFFULL) return 0;
    *out = v;
    return 1;
  }

  for (; s[i]; i++) {
    if (s[i] == ',') { if (part) return 0; part = 1; hi = (uint8_t)v; v = 0; continue; }
    if (s[i] == ' ') break;
    if (s[i] < '0' || s[i] > '9') return 0;
    v = v * 10 + (uint64_t)(s[i] - '0');
    if (v > 0xFFFFFFFFULL) return 0;
    n++;
  }
  if (!n) return 0;

  if (part) {                    /* "50,39832": старший байт + младшие 16 бит */
    if (v > 0xFFFF) return 0;
    v = ((uint64_t)hi << 16) | v;
  }
  if (v > 0xFFFFFFFFFFULL) return 0;
  *out = v;
  return 1;
}

/* -------------------------------- вывод --------------------------------- */
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(LED_PIN, OUTPUT);
  ledWrite(0);
  ledT = micros();

  Serial.println();
  Serial.println(F("=== ЗАПИСЬ НОМЕРА В БОЛВАНКУ T5577 (EM-Marine, 125 кГц) ==="));

  if (!parseNum(CARD_NUM_TEXT, &target)) {
    Serial.print(F("!! НЕ РАЗОБРАЛ НОМЕР: \""));
    Serial.print(CARD_NUM_TEXT);
    Serial.println(F("\" — правьте CARD_NUM_TEXT"));
    while (1) { ledTick(); }
  }
  Serial.print(F("Номер: "));
  printCard(target);

  /* Сколько бит номера сравнивать. Короткая форма (042,62599) — это 24 бита,
     и старшие 16 бит карты в ней не заданы: у настоящего ключа там лежит
     0x4B00, и прибор считал его чужим, хотя номер на экране совпадал. */
  idMask = (target > 0xFFFFFFULL) ? 0xFFFFFFFFFFULL : 0xFFFFFFULL;
  Serial.print(F("Сравниваю "));
  if (idMask == 0xFFFFFFULL) Serial.println(F("24 бита номера"));
  else                       Serial.println(F("40 бит номера"));

  eepLoad();
  if (fullValid) {
    Serial.print(F("Полный номер карты-образца запомнен: 0x"));
    printHex(fullId, 10);
    Serial.println(F(" — его и запишу в болванку"));
  } else {
    Serial.println(F("Полного номера пока нет: приложите ключ, прибор снимет его сам"));
  }

  fieldInit();
  {
    uint8_t  i;
    uint16_t sum = 0;

    /* 1) уровень узла без поля: от него считаем амплитуду */
    fieldOff();
    delay(5);
    ADCSRB = 0;
    ADMUX  = (1 << REFS0);
    DIDR0 |= (1 << ADC0D);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1);
    for (i = 0; i < 8; i++) {
      ADCSRA |= (1 << ADSC);
      while (ADCSRA & (1 << ADSC)) ;
      sum += ADC;
    }
    fieldDc = (uint16_t)(sum / 8);

    /* 2) включаем поле и калибруем фазу ровно как readStart() в marine.ino */
    fieldOn();
    delay(10);
    DIDR0  |= (1 << ADC0D);
    ADMUX   = (1 << REFS0);
    ADCSRB  = 5;
    OCR1B   = adcPhase;
    ADCSRA  = (1 << ADEN) | (1 << ADATE) | (1 << ADPS2) | (1 << ADPS1);
    TIFR1   = (1 << OCF1B);
    adcCalibPhase();
    adcStop();
    if (fieldIsOn()) fieldOff();

    /* 3) опора поля наберётся сама за первые восемь окон чтения (levelWindow),
       а пока она копится, прибор уже читает карты — ждать нечего */
  }

  Serial.println(F("[ГОТОВ] поле включено, читаю катушку. Диод мигает 1 Гц."));
  Serial.println(F("        Пока кадра нет — прибор ничего не делает, кроме чтения."));
}

/* Поле и размах в окне: сглаживаем уровень и копим опору в первых окнах.
   Биение расстроенного контура гуляет на ±6 %, отсюда AMP_TAU и восемь окон
   на опору — иначе 6..7 % от карты не отличить от качки. */
static void levelWindow(void) {
  ampWin = ampAt(rdAvg);

  if (baseWins < BASE_WINS) {
    if (!baseWins) { ampMinB = ampWin; ampMaxB = ampWin; baseAmp = ampWin; }
    if (ampWin < ampMinB) ampMinB = ampWin;
    if (ampWin > ampMaxB) ampMaxB = ampWin;
    baseWins++;
    baseAmp = (uint16_t)(((uint32_t)baseAmp * (baseWins - 1) + ampWin) / baseWins);
    ampFast = baseAmp;
    if (baseWins == BASE_WINS) {
      Serial.print(F("[КАЛИБРОВКА] опора поля "));
      Serial.print(baseAmp);
      Serial.print(F(", окна "));
      Serial.print(ampMinB);
      Serial.print(F(".."));
      Serial.print(ampMaxB);
      Serial.println(F(" — по этой опоре вижу молчащую болванку"));
    }
    return;
  }

  ampFast = (uint16_t)((int32_t)ampFast +
                       (((int32_t)ampWin - (int32_t)ampFast) / (int32_t)AMP_TAU));

  /* опора ползёт только когда карты точно нет */
  if (!cardSeen && !blankRun && baseAmp) {
    uint32_t d = (ampWin > baseAmp) ? (uint32_t)(ampWin - baseAmp)
                                    : (uint32_t)(baseAmp - ampWin);
    if (d * 100UL <= (uint32_t)baseAmp * 2UL)
      baseAmp = (uint16_t)(((uint32_t)baseAmp * 15UL + ampWin) / 16UL);
  }
}

/* Молчащая карта: контур нагружен, а кадра нет — это болванка до записи. */
static uint8_t blankHit(void) {
  if (baseWins < BASE_WINS) return 0;
  if (dropPct(ampFast) < BLANK_PCT) { blankRun = 0; return 0; }
  if (blankRun < 200) blankRun++;
  return (blankRun >= BLANK_WINS);
}

/* Показать, что в карте: сразу при смене номера и раз в секунду потом */
static void showRead(uint64_t id) {
  if (readShownId == id && (uint32_t)(millis() - readShownT) < 1000UL) return;
  readShownId = id;
  readShownT  = millis();
  if (state == ST_READ) Serial.print(F("[ЧТЕНИЕ] в карте "));
  else                  Serial.print(F("[КАРТА] "));
  printCard(id);
}

/* Печать «жду» — признак жизни, не чаще раза в 10 с */
static void logIdle(void) {
  uint32_t now = millis();
  if ((uint32_t)(now - lastLogT) < 10000UL) return;
  lastLogT = now;
  Serial.print(F("[ЖДУ] поле "));
  Serial.print(ampFast);
  Serial.print('/');
  Serial.print(baseAmp);
  Serial.print(F(" (окно "));
  Serial.print(ampWin);
  Serial.print(F("), просадка "));
  Serial.print(dropPct(ampFast));
  Serial.println(F("%, кадров нет — приложите карту"));
}

/* Запись номера в болванку и проверка. Возвращает 1, если карта приняла. */
static void doWrite(void) {
  writeNum = fullValid ? fullId : target;
  Serial.print(F("[ПИШУ] номер 0x"));
  printHex(writeNum, 10);
  Serial.print(F(" — на бирке это "));
  printNum(writeNum);
  Serial.println();
  if (!fullValid && idMask != 0xFFFFFFFFFFULL) {
    Serial.println(F("[ПИШУ] полного номера нет — в шапке только младшие 24 бита."));
    Serial.println(F("       Приложите сначала сам ключ: прибор снимет с него"));
    Serial.println(F("       все 40 бит и запишет их в болванку."));
  }

  if (writeTarget()) {
    Serial.print(F("[ГОТОВО] это карта T5577 — запись приняла. В карте 0x"));
    printHex(writeNum, 10);
    Serial.print(F(" — "));
    printNum(writeNum);
    Serial.println(F(", номер совпадает с номером из шапки"));
    writeFail = 0;
    blocked   = 0;
    state     = ST_READ;
    readShownId = 0;
    return;
  }

  writeFail++;
  if (writeFail > 1) {
    Serial.print(F("[ОТКАЗ] снова не приняла — попытка "));
    Serial.print(writeFail);
    Serial.println(F(" из 3"));
  } else if (verifyGot) {
    Serial.println(F("[ОТКАЗ] карта запись не приняла:"));
    Serial.print(F("        после записи в карте по-прежнему "));
    printNum(verifySeen);
    Serial.print(F(" (0x"));
    printHex(verifySeen, 10);
    Serial.print(F("), а нужно "));
    printNum(writeNum);
    Serial.println();
    Serial.println(F("        Номер не изменился — значит это ОДНОРАЗОВАЯ карта"));
    Serial.println(F("        EM4100 (OTP) или карта под паролем. Такую не переписать,"));
    Serial.println(F("        нужна болванка T5577."));
  } else {
    Serial.println(F("[ОТКАЗ] карта запись не приняла:"));
    Serial.println(F("        после записи карта вообще не читается: поле слабое,"));
    Serial.println(F("        карта далеко или это не T5577."));
  }

  if (writeFail >= 3) {
    blocked = 1;
    Serial.println(F("[СТОП] Больше в эту карту не пишу — дальше только чтение:"));
    Serial.println(F("       видно, что в ней осталось. Уберёте — снова буду ждать."));
    state       = ST_READ;
    readShownId = 0;
    writeFail   = 0;
    return;
  }
  Serial.print(F("[ПОВТОР] попытка "));
  Serial.print(writeFail);
  Serial.println(F(" из 3, пауза 2 с"));
  waitLed(RETRY_MS);
}

void loop() {
  uint64_t id  = 0;
  uint8_t  got;

  ledTick();

  /* Поле держим включённым, как marine: карту ищет декодер, а не уровень. */
  if (!fieldIsOn()) { fieldOn(); delay(3); }

  got = readCard(&id, READ_MS);
  levelWindow();

  if (got) {
    quietWin = 0;
    cardSeen = 1;
    blankRun = 0;
    showRead(id);

    if (state != ST_WAIT) return;            /* решение уже принято — читаем */

    if (idMatch(id)) {
      Serial.println(F("[СОВПАЛО] номер совпал с номером из шапки — писать не надо"));
      if ((id & 0xFFFFFFFFFFULL) != target) {
        Serial.print(F("        в карте ещё старшие биты: полный номер 0x"));
        printHex(id & 0xFFFFFFFFFFULL, 10);
        Serial.print(F(", а в шапке задано 0x"));
        printHex(target, 10);
        Serial.println(F(" — эти биты прибор не сравнивает"));
        if (!fullValid || fullId != (id & 0xFFFFFFFFFFULL)) {
          fullId    = id & 0xFFFFFFFFFFULL;
          fullValid = 1;
          eepSave();
          Serial.print(F("        [ЗАПОМНИЛ] это номер карты-образца 0x"));
          printHex(fullId, 10);
          Serial.println(F(" — его запишу в болванку"));
        }
      }
      state       = ST_READ;
      readShownId = 0;
      shownId     = id;
      return;
    }

    Serial.print(F("[ЧУЖОЙ] в карте "));
    printNum(id);
    Serial.print(F(", а нужно "));
    printNum(target);
    Serial.println(F(" — пишу номер из шапки"));
    doWrite();
    return;
  }

  /* Кадра нет. Либо карты нет, либо болванка молчит. */
  if (state != ST_WAIT) {
    if (++quietWin < QUIET_WINS) return;
    quietWin = 0;
    if (!blocked && blankHit()) {            /* это болванка, а не «убрали» */
      Serial.println(F("[БОЛВАНКА] кадра нет, но контур нагружен — пишу номер"));
      doWrite();
      return;
    }
    cardSeen = 0;
    blocked  = 0;
    state    = ST_WAIT;
    readShownId = 0;
    Serial.println(F("[ЧТЕНИЕ] кадров нет — карту убрали, снова жду новую"));
    return;
  }

  if (blankHit()) {
    Serial.print(F("[БОЛВАНКА] карта на катушке молчит (просадка "));
    Serial.print(dropPct(ampFast));
    Serial.println(F("%), кадра нет — пишу номер и конфиг"));
    doWrite();
    return;
  }

  logIdle();
}
