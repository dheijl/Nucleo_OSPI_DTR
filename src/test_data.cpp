// Test data: loopback data per transfer, transfer seeds, the harvested
// transfers, and the crafted read-calibration patterns (cp<n>, g...).

#include "test_data.h"
#include "au_ospi.h"

ContextConfig ctx_cfg;
Harvested harv[HARV_MAX];
uint32_t harv_count = 0;

// Scrambles x (multiply / xorshift hash), so that consecutive transfer
// numbers give unrelated seeds.
static uint32_t mix32(uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// Fills p with the n bytes of loopback data of transfer i: xorshift32,
// seeded from seed and i, so the same arguments always give the same data.
void loop_data(uint32_t seed, uint32_t i, uint8_t *p, uint32_t n) {
  uint32_t s = mix32(seed * 0x9E3779B9U + i);
  if (s == 0) {
    s = 1;
  }
  // byte b of each word is s >> 8b, i.e. the word stored little-endian:
  // whole words in one store (the byte stores took 3.7 us per 256 bytes,
  // STEPS: fill, 2026-12-09), the last 1..3 bytes one at a time
  uint32_t k = 0;
  for (; k + 4 <= n; k += 4) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    memcpy(p + k, &s, 4);
  }
  if (k < n) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    for (uint32_t b = 0; k + b < n; b++) {
      p[k + b] = s >> (8 * b);
    }
  }
}

// The seed of transfer i (the Au maps 0 like prbs_fill), made usable by
// au::valid_seed: even, and not in the top 64 KB.
uint32_t xfer_seed_of(uint32_t seed, uint32_t i) {
  return au::valid_seed(mix32(seed * 0x9E3779B9U + i));
}

// Fills p with the first n bytes of harvested transfer k (PRBS or loopback
// data): what was on the bus when it failed, if n is the length it had then.
void harvest_fill(uint32_t k, uint8_t *p, uint32_t n) {
  const Harvested &h = harv[k];
  if (h.prbs) {
    au::prbs_fill(xfer_seed_of(h.seed, h.i), p, n);
  } else {
    loop_data(h.seed, h.i, p, n);
  }
}

// Handles h<seed>:<i>, hp<seed>:<i>, hc, h and h? (see the top of main.cpp);
// a is the text after the h. Adding a transfer prints nothing if it works.
void harvest_cmd(const char *a) {
  if (a[0] == 0 || a[0] == '?') {
    Serial.println("harvest: " + String(harv_count) + " transfers");
    return;
  }
  if (a[0] == 'c') {
    harv_count = 0;
    Serial.println("harvest: " + String(harv_count) + " transfers");
    return;
  }
  const bool prbs = a[0] == 'p';
  if (prbs) {
    a++;
  }
  const char *colon = strchr(a, ':');
  if (!colon || !isdigit((unsigned char)a[0]) ||
      !isdigit((unsigned char)colon[1])) {
    Serial.println("harvest: must be h<seed>:<i>, hp<seed>:<i>, hc or h?");
    return;
  }
  if (harv_count >= HARV_MAX) {
    Serial.println("harvest: list full (" + String(HARV_MAX) + " transfers)");
    return;
  }
  harv[harv_count++] = {(uint32_t)strtoul(a, nullptr, 10),
                        (uint32_t)strtoul(colon + 1, nullptr, 10), prbs};
}

// Crafted read-calibration data (cp<n>): worst cases for 8-line reads,
// which random data hits only about once in a million transfers (found at
// 80 MHz: IO0 rising next to a low IO1 while six lines fall, "FC 01 DB";
// an isolated one-transfer low pulse on IO1 at byte 0). Built from 3-byte
// chunks t0 t1 t2:
//  - crosstalk, for every victim line v, victim level V and "odd" aggressor
//    s (one of the 7 other lines, or none): the victim holds V for t0 and
//    t1 while the rest switch ~V -> V -> ~V and s switches the other way
//    (V -> ~V -> ~V); at t2 the victim switches too. 8 x 2 x 8 = 128 chunks.
//  - isolated pulses, for every line v and level P: all lines P, then v
//    alone ~P for one transfer, then all P again. 8 x 2 = 16 chunks.
// The Nucleo stores a buffer with a loop write and reads it back, so the
// Au needs nothing new. Buffers (variants) 0..7: byte 0 is FF with line k
// low (an isolated pulse right after the FF preamble), byte 1 FF, then 84
// chunks from chunk 18k on (wrapping), starting at byte 2 for even k and
// byte 3 for odd k (both byte parities), the rest pseudo-random.
// Then the generic families used in link and DDR training:
//  8  PRBS7 per line (x^7 + x^6 + 1, ITU-T O.150): 256 bits per line hold
//     the 127-bit sequence twice, so every 7-bit history occurs on every
//     line (ISI); line l starts 16 l bits later, so neighbours are
//     uncorrelated.
//  9  the same inverted.
//  10 simultaneous switching: 00/FF and 55/AA toggling, walking 1s and 0s,
//     single lines against a quiet bus (byte 0 = 00: all lines fall right
//     after the preamble).
//  11 long runs then one transition: 13 transfers at one level, then all
//     lines, or one line, switch (00 -> FF, FF -> 00, 00 -> line l,
//     FF -> all but line l).
constexpr uint32_t PAT_CHUNKS = 144;

// Writes the 3 bytes of chunk c (0..PAT_CHUNKS - 1) to t: 0..127 are the
// crosstalk chunks, the rest the isolated pulses (see above).
static void pattern_chunk(uint32_t c, uint8_t *t) {
  if (c < 128) {
    const uint32_t v = c >> 4;       // victim
    const uint32_t V = (c >> 3) & 1; // its level
    const uint32_t sa = c & 7; // odd aggressor: line sa, or none if sa == v
    const uint8_t vb = 1u << v;
    const uint8_t sb = sa == v ? 0 : 1u << sa;
    const uint8_t rest = (uint8_t)~(vb | sb);
    const uint8_t hi = V ? 0xFF : 0x00,
                  lo = (uint8_t)~hi; // V and ~V on all lines
    t[0] = (lo & rest) | (hi & sb) | (hi & vb);
    t[1] = (hi & rest) | (lo & sb) | (hi & vb);
    t[2] = lo;
  } else {
    const uint32_t v = (c - 128) >> 1;
    const uint8_t P = ((c - 128) & 1) ? 0xFF : 0x00;
    t[0] = P;
    t[1] = P ^ (uint8_t)(1u << v);
    t[2] = P;
  }
}

// Bit i of the PRBS7 sequence (x^7 + x^6 + 1, from all ones), which repeats
// every 127 bits. The sequence is computed once, at the first call.
static uint8_t prbs7_bit(uint32_t i) {
  static uint8_t seq[127];
  static bool init = false;
  if (!init) {
    uint32_t r = 0x7F;
    for (uint32_t k = 0; k < 127; k++) {
      const uint32_t b = ((r >> 6) ^ (r >> 5)) & 1;
      seq[k] = b;
      r = ((r << 1) | b) & 0x7F;
    }
    init = true;
  }
  return seq[i % 127];
}

// Fills p (PAT_LEN bytes) with generic buffer k, 8..11 (see above): PRBS7,
// PRBS7 inverted, simultaneous switching, or long runs.
static void pattern_generic(uint32_t k, uint8_t *p) {
  uint32_t at = 0;
  auto put = [&](uint8_t b) {
    if (at < PAT_LEN) {
      p[at++] = b;
    }
  };
  switch (k) {
  case 8:
  case 9:
    for (uint32_t i = 0; i < PAT_LEN; i++) {
      uint8_t b = 0;
      for (uint32_t l = 0; l < 8; l++) {
        b |= prbs7_bit(i + 16 * l) << l;
      }
      put(k == 9 ? (uint8_t)~b : b);
    }
    break;
  case 10:
    for (int i = 0; i < 32; i++) {
      put(0x00);
      put(0xFF);
    }
    for (int i = 0; i < 32; i++) {
      put(0x55);
      put(0xAA);
    }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) {
        put(1u << l);
      }
    }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) {
        put((uint8_t)~(1u << l));
      }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) {
        put(0x00);
        put(1u << l);
      }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) {
        put(0xFF);
        put((uint8_t)~(1u << l));
      }
    }
    break;
  default: // 11
    for (int seg = 0; seg < 18; seg++) {
      uint8_t run, last;
      if (seg == 0) {
        run = 0x00;
        last = 0xFF;
      } else if (seg == 1) {
        run = 0xFF;
        last = 0x00;
      } else if (seg < 10) {
        run = 0x00;
        last = 1u << (seg - 2);
      } else {
        run = 0xFF;
        last = (uint8_t)~(1u << (seg - 10));
      }
      for (int i = 0; i < 13; i++) {
        put(run);
      }
      put(last);
    }
    while (at < PAT_LEN) {
      put(0xFF);
    }
    break;
  }
}

// g<L> (L > 0) or g<before>:<after>[:<k>[:<hex>]]: instead of the 12 buffers,
// cp<n> reads 4 buffers that each hold the real bytes 171-before ..
// 171+after of seed 1 transfer 4366010 at their own place (byte 171 = 01
// between FC and DB: IO1 read as 1 at y77 every time, y78 1 in 3), with
// different pseudo-random bytes around them. g<L> = g<L>:<L>; L >= 171 is
// the whole transfer (as --only). With k (signed), byte 171+k is inverted
// (all 8 bits; random would keep a needed bit half the time), or with a
// hex mask only those lines are flipped. Shows which part of the context
// the failure needs.
constexpr uint32_t CTX_T = 4366010;
constexpr uint32_t CTX_BYTE = 171;

// The range a..b (inclusive) of real bytes that ctx_cfg selects around
// CTX_BYTE, limited to the PAT_LEN bytes of the buffer.
// a <= b always: context_cmd limits before and after, so CTX_BYTE + after
// can't wrap.
static void context_range(uint32_t &a, uint32_t &b) {
  a = ctx_cfg.before >= CTX_BYTE ? 0 : CTX_BYTE - ctx_cfg.before;
  b = CTX_BYTE + ctx_cfg.after >= PAT_LEN ? PAT_LEN - 1
                                          : CTX_BYTE + ctx_cfg.after;
}

// Fills p (PAT_LEN bytes) with context buffer k: pseudo-random bytes that
// differ per k, around the real bytes ctx_cfg selects, with one of those
// flipped if ctx_cfg.ko is set.
static void context_fill(uint32_t k, uint8_t *p) {
  static uint8_t real[PAT_LEN];
  loop_data(1, CTX_T, real, PAT_LEN);
  loop_data(0xBAC60000U + k, 0, p, PAT_LEN); // the surroundings
  uint32_t a, b;
  context_range(a, b);
  memcpy(p + a, real + a, b - a + 1);
  if (ctx_cfg.ko) {
    const int32_t at = (int32_t)CTX_BYTE + ctx_cfg.ko_at;
    if (at >= 0 && at < (int32_t)PAT_LEN) {
      p[at] = real[at] ^ ctx_cfg.ko_mask;
    }
  }
}

// Describes the context setting for the cp header and the g command, e.g.
// "bytes 167..175 of seed 1 transfer 4366010 real (C7 50 81 FC [01] DB FE 0F
// AB), byte 168 inverted".
String context_desc() {
  if (!ctx_cfg.on) {
    return "off (the 12 buffers)";
  }
  static uint8_t real[PAT_LEN];
  loop_data(1, CTX_T, real, PAT_LEN);
  uint32_t a, b;
  context_range(a, b);
  String d = "bytes " + String(a) + ".." + String(b) + " of seed 1 transfer " +
             String(CTX_T) + " real";
  if (b - a <= 16) {
    d += " (";
    for (uint32_t q = a; q <= b; q++) {
      const char *hx = "0123456789ABCDEF";
      if (q > a)
        d += " ";
      if (q == CTX_BYTE)
        d += "[";
      d += hx[real[q] >> 4];
      d += hx[real[q] & 15];
      if (q == CTX_BYTE)
        d += "]";
    }
    d += ")";
  }
  if (ctx_cfg.ko) {
    d += ", byte " + String((int32_t)CTX_BYTE + ctx_cfg.ko_at);
    if (ctx_cfg.ko_mask == 0xFF) {
      d += " inverted";
    } else {
      d += " lines";
      for (uint32_t l = 0; l < 8; l++) {
        if (ctx_cfg.ko_mask >> l & 1) {
          d += " IO" + String(l);
        }
      }
      d += " flipped";
    }
  }
  return d;
}

// Handles g<L> and g<before>:<after>[:<k>[:<hex>]]: stores it in ctx_cfg and
// prints the result. a is the text after the g. A negative length, or a byte
// 171+k outside the buffer, is refused and leaves the setting as it was.
void context_cmd(const char *a) {
  ContextConfig c;
  // signed, so that "-10" is seen as negative; too large a number becomes
  // INT32_MAX, which is the whole transfer (context_range)
  const int32_t before = strtol(a, nullptr, 10);
  int32_t after = before;
  const char *c1 = strchr(a, ':');
  if (!c1) {
    c.on = before != 0;
  } else {
    c.on = true;
    after = strtol(c1 + 1, nullptr, 10);
    const char *c2 = strchr(c1 + 1, ':');
    if (c2) {
      c.ko = true;
      c.ko_at = strtol(c2 + 1, nullptr, 10);
      const char *c3 = strchr(c2 + 1, ':');
      c.ko_mask = c3 ? (uint8_t)strtoul(c3 + 1, nullptr, 16) : 0xFF;
    }
  }
  constexpr int32_t KO_MIN = -(int32_t)CTX_BYTE;
  constexpr int32_t KO_MAX = (int32_t)(PAT_LEN - 1 - CTX_BYTE);
  if (before < 0 || after < 0 || c.ko_at < KO_MIN || c.ko_at > KO_MAX) {
    // not "cp context": loop_test.py takes that as accepted
    Serial.println("g: lengths must be 0 or more, k " + String(KO_MIN) + ".." +
                   String(KO_MAX) + "; setting unchanged");
    return;
  }
  c.before = before;
  c.after = after;
  ctx_cfg = c;
  Serial.println("cp context: " + context_desc());
}

// Fills p (PAT_LEN bytes) with buffer k of cp<n>: a context buffer if g<L> is
// on, else one of the 12 crafted ones (0..7 chunks, 8..11 generic). seed is
// that of the pseudo-random background of 0..7.
void pattern_fill(uint32_t k, uint8_t *p, uint32_t seed) {
  if (ctx_cfg.on) {
    context_fill(k, p);
    return;
  }
  if (k >= 8) {
    pattern_generic(k, p);
    return;
  }
  loop_data(seed, 0xC0DE0000U + k, p, PAT_LEN); // pseudo-random background
  p[0] = (uint8_t)~(1u << (k & 7));
  p[1] = 0xFF;
  uint32_t at = 2 + (k & 1);
  for (uint32_t m = 0; m < 84 && at + 3 <= PAT_LEN; m++, at += 3) {
    pattern_chunk((18 * k + m) % PAT_CHUNKS, p + at);
  }
}
