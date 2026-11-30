/* ---------------------------------------------------------------------------
  Репозиторий: https://github.com/isemaster/EM4100writer
  Файл: resonance/resonance.ino — где на самом деле резонанс контура L1 || C1

  СОСТОЯНИЕ: проверено на железе (ноябрь 2026) — скан реальной платы дал
  пик 176.65 кГц при C1 = 30 нФ (катушка намотана на пробке от шампанского).
  Результат лежит в resonance/резонанс.txt и resonance/Лог.txt.

  Сборка: Arduino IDE, плата Arduino Mega 2560, монитор порта 115200.
  Правьте только C_INST_NF — ёмкость, которая стоит на плате сейчас.

  --------------------------------------------------------------------------- */

/*
  ============================================================================
  resonance.ino — где на самом деле резонанс контура L1 || C1
  Arduino Mega 2560. Старт по Reset, монитор порта 115200.

  Что делает:
    1) гонит на D11 меандр 50% и меняет частоту 50..200 кГц шагом 5 кГц;
    2) на каждой частоте делает 5 замеров размаха на A0
       (развёртка фазы: 64 точки на период, берём max-min по точкам);
    3) печатает таблицу с полосками и находит пик;
    4) уточняет пик параболой по трём точкам и считает, сколько ёмкости
       нужно, чтобы попасть на 125.0 кГц.

  Подключение — как в приборе, перепаивать ничего не надо:
      D11 --[220 Ом]-- узел ТАНКА -- провод -- A0
      узел ТАНКА --- L1 (30 витков, ~46 мкГн) --- +3.3 В
      узел ТАНКА --- C1 --- +3.3 В        (C1 параллельно L1)

  ВАЖНО: C_INST_NF — ёмкость, которая СТОИТ СЕЙЧАС. Расчёт рекомендации
  считается от неё, поэтому после замены конденсатора правьте это число
  и прогоняйте скан ещё раз.
  ============================================================================
*/

#define C_INST_NF     30.0f      /* <-- сколько нанофарад на плате сейчас */
#define F_MIN_HZ      50000UL
#define F_MAX_HZ     200000UL
#define F_STEP_HZ      5000UL
#define F_TARGET_HZ  125000.0f
#define MEAS_PER_PT   5          /* замеров на каждую частоту */
#define PHASES        64         /* точек фазы на период */
#define SETTLE_US     2000UL     /* пауза после смены частоты */

#define COIL_PIN      11         /* D11 = PB5 = OC1A */
#define SENSE_PIN     A0

#define NPTS (((F_MAX_HZ - F_MIN_HZ) / F_STEP_HZ) + 1)

static uint16_t topOf[NPTS];       /* значение ICR1 на каждой точке */
static float    fAct[NPTS];        /* реальная частота, Гц */
static float    sp[NPTS][MEAS_PER_PT];
static float    avgSp[NPTS];

/* ------------------------------ таймер ---------------------------------- */
/* Mode 14: f = F_CPU / (1 + ICR1), скважность 50% через OCR1A.
   OCR1B не выводится на ногу (COM1B = 0), он нужен только как метка фазы. */
static uint16_t pwmOn(uint32_t hz) {
  uint32_t top = (F_CPU + hz / 2) / hz;
  if (top < 4) top = 4;
  if (top > 65535UL) top = 65535UL;

  TCCR1B = 0;                          /* стоп */
  TCCR1A = 0;
  TCNT1  = 0;
  ICR1   = (uint16_t)(top - 1);
  OCR1A  = (uint16_t)(top / 2);        /* ~50% */
  OCR1B  = 0;
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS10);
  return (uint16_t)(top - 1);
}

static void pwmOff(void) {
  TCCR1B = 0;
  TCCR1A = 0;
  pinMode(COIL_PIN, INPUT);            /* танк не нагружаем */
}

/* -------------------------------- АЦП ----------------------------------- */
static uint16_t adcOnce(void) {
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) ;
  return ADCW;
}

/* Размах за один период: 64 фазы, на каждой берём один отсчёт.
   Метка фазы — совпадение Timer1 с OCR1B, поэтому выборка всегда
   привязана к несущей и не «стоит» на одной точке синуса. */
static uint16_t measureSpan(uint16_t top) {
  uint16_t i, v, mn = 1023, mx = 0;
  for (i = 0; i < PHASES; i++) {
    OCR1B = (uint16_t)(((uint32_t)i * ((uint32_t)top + 1)) / PHASES);
    TIFR1 = (uint8_t)(1 << OCF1B);                 /* сбросить старый флаг */
    while (!(TIFR1 & (1 << OCF1B))) ;              /* ждём эту фазу */
    TIFR1 = (uint8_t)(1 << OCF1B);
    v = adcOnce();
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  return (uint16_t)(mx - mn);
}

/* ---------------------------- печать утилит ----------------------------- */
static void bar(float v, float vmax, uint8_t width) {
  uint8_t n = vmax > 0.0f ? (uint8_t)(v / vmax * width + 0.5f) : 0;
  if (n > width) n = width;
  Serial.print(' ');
  while (n--) Serial.print('#');
}

/* число фиксированной ширины, чтобы колонки не разъезжались */
static void p4(uint16_t v) {
  if (v < 1000) Serial.print(' ');
  if (v < 100)  Serial.print(' ');
  if (v < 10)   Serial.print(' ');
  Serial.print(v);
}

static void pF1(float v) {           /* 5 знаков: 1023.0 */
  if (v < 1000.0f) Serial.print(' ');
  if (v < 100.0f)  Serial.print(' ');
  if (v < 10.0f)   Serial.print(' ');
  Serial.print(v, 1);
}

/* -------------------------------- скан ---------------------------------- */
void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(SENSE_PIN, INPUT);
  pinMode(COIL_PIN, OUTPUT);
  digitalWrite(COIL_PIN, LOW);

  DIDR0  |= (1 << ADC0D);              /* цифровой буфер A0 выключен */
  ADMUX   = (1 << REFS0);              /* A0, опора AVCC = 5 В */
  ADCSRA  = (1 << ADEN) | (1 << ADPS2);/* делитель 16 -> 1 МГц */
  (void)adcOnce();                     /* первый холостой отсчёт */

  Serial.println();
  Serial.println(F("=== СКАНЕР РЕЗОНАНСА: 50..200 кГц, шаг 5 кГц, 5 замеров ==="));
  Serial.print(F("C1 на плате: "));
  Serial.print(C_INST_NF, 1);
  Serial.println(F(" нФ (правьте C_INST_NF в начале скетча)"));
  Serial.println(F("A0 — прямо с узла танка, опора 5 В; D11 — меандр 50%"));
  Serial.println();

  uint8_t i, m;
  float vmax = 0.0f;

  for (i = 0; i < NPTS; i++) {
    uint32_t hz  = F_MIN_HZ + (uint32_t)i * F_STEP_HZ;
    uint16_t top = pwmOn(hz);
    topOf[i] = top;
    fAct[i]  = (float)F_CPU / ((float)top + 1.0f);
    delayMicroseconds(SETTLE_US);

    float sum = 0.0f;
    for (m = 0; m < MEAS_PER_PT; m++) {
      uint16_t s = measureSpan(top);
      sp[i][m] = (float)s;
      sum += (float)s;
    }
    avgSp[i] = sum / (float)MEAS_PER_PT;
    if (avgSp[i] > vmax) vmax = avgSp[i];
  }
  pwmOff();

  /* ---- таблица ---- */
  Serial.println(F(" кГц | з1   з2   з3   з4   з5  | средн |  размах"));
  Serial.println(F("-----+-------------------------+-------+------------------------------"));
  for (i = 0; i < NPTS; i++) {
    if (fAct[i] < 100000.0f) Serial.print(' ');
    Serial.print(fAct[i] / 1000.0f, 1);
    Serial.print(F(" |"));
    for (m = 0; m < MEAS_PER_PT; m++) {
      Serial.print(' ');
      p4((uint16_t)(sp[i][m] + 0.5f));
    }
    Serial.print(F(" | "));
    pF1(avgSp[i]);
    Serial.print(F(" |"));
    bar(avgSp[i], vmax, 40);
    Serial.println();
  }

  /* ---- пик ---- */
  uint8_t imax = 0;
  for (i = 1; i < NPTS; i++) if (avgSp[i] > avgSp[imax]) imax = i;

  Serial.println();
  if (vmax < 15.0f) {
    Serial.println(F("[!] размах почти нулевой на всех частотах —"));
    Serial.println(F("    проверьте, что D11 через 220 Ом идёт на узел танка,"));
    Serial.println(F("    а узел подключён к A0."));
    Serial.println(F("----------------------------------------------------------------"));
    return;
  }

  float fGrid = fAct[imax];
  float fPeak = fGrid;
  Serial.print(F("ПИК по сетке:    "));
  Serial.print(fGrid / 1000.0f, 2);
  Serial.print(F(" кГц, размах "));
  Serial.println(avgSp[imax], 0);

  if (imax == 0 || imax == NPTS - 1) {
    Serial.println(F("[!] пик на краю диапазона 50..200 кГц: резонанс вне него,"));
    Serial.println(F("    считать ёмкость по такому пику нельзя."));
    Serial.println(F("    Поставьте другой C1 (резонанс ниже 50 кГц — ёмкость больше,"));
    Serial.println(F("    выше 200 кГц — меньше) и прогоните скан снова."));
    Serial.println(F("Готово. Reset — повторить."));
    return;
  } else {
    /* парабола по трём точкам вокруг максимума */
    float y0 = avgSp[imax - 1], y1 = avgSp[imax], y2 = avgSp[imax + 1];
    float den = y0 - 2.0f * y1 + y2;
    if (den < -0.001f || den > 0.001f) {
      float d = 0.5f * (y0 - y2) / den;        /* -0.5..+0.5 шага */
      if (d > 0.5f)  d = 0.5f;
      if (d < -0.5f) d = -0.5f;
      float step = (fAct[imax + 1] - fAct[imax - 1]) / 2.0f;
      fPeak = fGrid + d * step;
    }
    Serial.print(F("ПИК уточнённый:  "));
    Serial.print(fPeak / 1000.0f, 2);
    Serial.println(F(" кГц (парабола по трём точкам)"));
  }

  /* ---- сколько ёмкости нужно ---- */
  float k     = (fPeak / F_TARGET_HZ) * (fPeak / F_TARGET_HZ);
  float cReq  = C_INST_NF * k;
  float dC    = cReq - C_INST_NF;
  float w     = 2.0f * 3.14159265f * fPeak;
  float lUH   = 1e15f / (w * w * C_INST_NF);     /* если вся ёмкость = C_INST */

  Serial.println(F("----------------------------------------------------------------"));
  Serial.print(F("Стоит "));
  Serial.print(C_INST_NF, 1);
  Serial.print(F(" нФ, резонанс "));
  Serial.print(fPeak / 1000.0f, 1);
  Serial.print(F(" кГц. Для 125.0 кГц нужно "));
  Serial.print(cReq, 1);
  Serial.println(F(" нФ:"));
  Serial.print(F("   C = C_стоит * (f_замер / 125)^2 = "));
  Serial.print(C_INST_NF, 1);
  Serial.print(F(" * "));
  Serial.print(k, 3);
  Serial.print(F(" = "));
  Serial.print(cReq, 1);
  Serial.println(F(" нФ"));

  if (dC >= 0.0f) {
    Serial.print(F("   ДОБАВИТЬ параллельно L1: +"));
  } else {
    Serial.print(F("   УБРАТЬ с платы: "));
  }
  Serial.print(dC < 0.0f ? -dC : dC, 1);
  Serial.println(F(" нФ"));

  Serial.print(F("Проверка: L = 1/((2*pi*f)^2*C) = "));
  Serial.print(lUH, 1);
  Serial.println(F(" мкГн (если вся ёмкость — это C_стоит)"));
  Serial.println(F("----------------------------------------------------------------"));
  Serial.println(F("Расчёт считает, что вся ёмкость контура — это C_INST_NF;"));
  Serial.println(F("паразитную ёмкость катушки и проводов не учитываем."));
  Serial.println(F("После замены конденсатора прогоните скан ещё раз:"));
  Serial.println(F("пик должен встать на 125 кГц +-2 кГц. Меняйте C_INST_NF."));
  Serial.println(F("Готово. Reset — повторить."));
}

void loop() {
  /* всё делается один раз в setup(); старт — по Reset */
}
