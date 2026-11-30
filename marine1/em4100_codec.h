/*
  em4100_codec.h -- EM4100 / EM-Marine: сборка кадра и декодер Манчестера.
  Чистый C, без зависимостей от Arduino: тот же код гоняется тестом на ПК.

  КАДР (64 бита; бит = 512 мкс = 64 периода 125 кГц):
    9 x '1'   заголовок
    10 групп по 5 бит: 4 бита данных (старший ниббл первым) + бит чётности (even)
    4 бита столбцовой чётности (even)
    1 стоп-бит '0'

  МАНЧЕСТЕР (описание протокола EM4100, Priority 1 Design):
    переход низкий->высокий = логическая 1
    переход высокий->низкий = логический 0
    => у бита 1 первая половина = низкий, вторая = высокий; у бита 0 наоборот.
    Значит значение бита = уровень сигнала во ВТОРОЙ половине бита.

  ДЕКОДЕР получает оцифрованную огибающую поля (0..255) с периодом ~1/4
  полубита (полубит 256 мкс -> отсчёт ~64 мкс):
    - порог считается по медленным min/max (амплитуда зависит от зазора);
    - каждый фронт = граница полубита, поэтому счётчик фазы сбрасывается на
      фронте, а середина полубита читается через EM_MID_SAMPLES отсчётов;
    - счётчик свободно заворачивается на EM_SPH, поэтому полубиты читаются и
      тогда, когда фронта на границе нет (два разных бита подряд);
    - биты берутся из каждой второй половины. Какая половина первая - до
      приёма неизвестно, поэтому поток идёт через ДВА декодера со сдвигом
      фазы 0 и 1, и кадр принимается тот, что прошёл все проверки чётности.
  Так декодер не зависит от абсолютной длительности полубита.
*/
#ifndef EM4100_CODEC_H
#define EM4100_CODEC_H

#include <stdint.h>
#include <string.h>

#define EM_PACKET_BITS 64
/* период отсчёта огибающей ~1/4 полубита (256 мкс) -> ~64 мкс */
#define EM_MID_SAMPLES 2   /* где внутри полубита брать уровень */
#define EM_SPH         4   /* сколько отсчётов в полубите (номинал) */
/* минимальный размах огибающей, ниже которого считаем, что сигнала нет */
#define EM_MIN_CONTRAST 10

/* ---------------- сборка кадра ---------------- */
static inline void em_build_packet(uint64_t id, uint8_t *p) {
  uint8_t nib[10], i, c, r, k = 0;
  for (i = 0; i < 10; i++) nib[i] = (uint8_t)((id >> (4 * (9 - i))) & 0x0F);
  for (i = 0; i < 9; i++) p[k++] = 1;               /* заголовок */
  {
    uint8_t col[4] = {0, 0, 0, 0};
    for (r = 0; r < 10; r++) {
      uint8_t rp = 0;
      for (c = 0; c < 4; c++) {
        uint8_t b = (nib[r] >> (3 - c)) & 1;
        p[k++] = b; rp ^= b; col[c] ^= b;
      }
      p[k++] = rp;                                  /* чётность строки */
    }
    for (c = 0; c < 4; c++) p[k++] = col[c];        /* чётность столбцов */
  }
  p[k++] = 0;                                       /* стоп-бит */
}

/* ---------------- проверка принятого кадра ---------------- */
static inline uint8_t em_decode_frame(const uint8_t *b, uint64_t *idOut) {
  uint8_t r, c, col[4] = {0, 0, 0, 0};
  uint64_t id = 0;
  for (r = 0; r < 9; r++) if (!b[r]) return 0;      /* ровно 9 единиц в начале */
  for (r = 0; r < 10; r++) {
    uint8_t v = 0, par = 0;
    for (c = 0; c < 4; c++) {
      uint8_t x = b[9 + r * 5 + c];
      v = (uint8_t)((v << 1) | x);
      par ^= x; col[c] ^= x;
    }
    if (par != b[9 + r * 5 + 4]) return 0;
    id = (id << 4) | v;
  }
  for (c = 0; c < 4; c++) if (col[c] != b[59 + c]) return 0;
  if (b[63]) return 0;                              /* стоп-бит = 0 */
  *idOut = id;
  return 1;
}

/* ---------------- декодер ---------------- */
/*
  Работает по паузам между фронтами огибающей, период отсчёта ~1/4 полубита:
    - фронт всегда есть в середине бита;
    - фронт на границе битов есть только тогда, когда два соседних бита равны;
    - значит пауза ~1 полубит -> роли фронтов чередуются (середина/граница),
      пауза ~2 полубита -> этот фронт серединный.
  Значение бита = уровень сигнала сразу после серединного фронта.
  Паузы берутся в отсчётах, поэтому дрейф частоты считывателя не важен.
  Полярность манчестера заранее неизвестна -> два декодера (0 и 1), кадр
  принимает тот, что прошёл проверки чётности, и он должен повториться.
*/
typedef struct {
  uint8_t hist[EM_PACKET_BITS];
  uint8_t hpos, hfill;
  uint8_t invert;      /* полярность манчестера */
  uint8_t seen;        /* сколько разных кадров уже принято (для подтверждения) */
  uint64_t lastId, prevId;
} em_bit_dec;

typedef struct {
  uint16_t vmin, vmax;
  uint8_t  prevLevel, started, contrast;
  uint16_t gap;        /* отсчётов с прошлого фронта */
  uint8_t  prevWasMid;
  uint16_t edges;
  uint8_t  winner;
  em_bit_dec bd[2];    /* полярность 0 и 1 */
} em_decoder;

static inline void em_dec_init(em_decoder *d) {
  memset(d, 0, sizeof(*d));
  d->vmin = 255;
  d->vmax = 0;
  d->bd[0].invert = 0;
  d->bd[1].invert = 1;
}

/* один бит в один из двух декодеров полярности */
static inline uint8_t em_bit_push(em_bit_dec *h, uint8_t level, uint64_t *idOut) {
  uint8_t i, lin[EM_PACKET_BITS];
  h->hist[h->hpos] = (uint8_t)(level ^ h->invert);
  h->hpos = (uint8_t)((h->hpos + 1) & (EM_PACKET_BITS - 1));
  if (h->hfill < EM_PACKET_BITS) h->hfill++;
  if (h->hfill < EM_PACKET_BITS) return 0;
  for (i = 0; i < EM_PACKET_BITS; i++)
    lin[i] = h->hist[(uint8_t)((h->hpos + i) & (EM_PACKET_BITS - 1))];
  if (!em_decode_frame(lin, idOut)) return 0;
  /* подтверждение: тот же номер уже был в одном из двух прошлых кадров
     (терпит один сбойный кадр и отсекает ложные приёмки) */
  if (*idOut == h->lastId || (h->seen > 1 && *idOut == h->prevId)) return 1;
  h->prevId = h->lastId;
  h->lastId = *idOut;
  if (h->seen < 2) h->seen++;
  return 0;
}

/* подать один отсчёт огибающей; вернуть 1 при принятом кадре (id в *idOut) */
static inline uint8_t em_dec_feed(em_decoder *d, uint8_t s, uint64_t *idOut) {
  uint16_t thr, hyst;
  uint8_t lvl, isMid, k;
  uint64_t id;

  /* адаптивные min/max -> порог с гистерезисом */
  if (s < d->vmin) d->vmin = s; else if (d->vmin < 255) d->vmin++;
  if (s > d->vmax) d->vmax = s; else if (d->vmax > 0) d->vmax--;
  d->contrast = (uint8_t)(d->vmax - d->vmin);
  if (d->contrast < EM_MIN_CONTRAST) { d->started = 0; return 0; }

  thr  = (uint16_t)((d->vmin + d->vmax) >> 1);
  hyst = (uint16_t)(d->contrast >> 3);
  if (hyst < 2) hyst = 2;

  lvl = d->prevLevel;
  if ((uint16_t)s > (uint16_t)(thr + hyst)) lvl = 1;
  else if ((uint16_t)s + hyst < thr) lvl = 0;

  if (!d->started) { d->prevLevel = lvl; d->started = 1; d->gap = 0; return 0; }

  if (lvl == d->prevLevel) {                 /* фронта нет */
    if (d->gap < 65535) d->gap++;
    return 0;
  }

  /* фронт */
  isMid = (uint8_t)((d->gap >= (uint16_t)(EM_SPH * 3 / 2)) ? 1 : !d->prevWasMid);
  d->prevWasMid = isMid;
  d->prevLevel = lvl;
  d->gap = 0;
  if (d->edges < 65535) d->edges++;
  if (!isMid) return 0;                      /* граница битов: бит не даёт */

  for (k = 0; k < 2; k++) {
    id = 0;
    if (em_bit_push(&d->bd[k], lvl, &id)) { d->winner = k; *idOut = id; return 1; }
  }
  return 0;
}

#endif /* EM4100_CODEC_H */
