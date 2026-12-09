// Test data: loopback data per transfer, transfer seeds, the harvested
// transfers, and the crafted read-calibration patterns (cp<n>, g...).

#include "test_data.h"
#include "au_ospi.h"
#include "console.h"

// loopback test settings (n, z, v, m)
uint32_t loop_len = 256;
uint32_t loop_seed = 1;
bool pat_ctx = false;     // g...: cp<n> reads real context instead of the 12 buffers
uint32_t ctx_before = 0;  //   real bytes before byte 171
uint32_t ctx_after = 0;   //   and after it
bool ctx_ko = false;      //   one context byte inverted:
int32_t ctx_ko_at = 0;    //   at 171 + this
uint8_t ctx_ko_mask = 0xFF; //  these bits of it (XOR)
Harvested harv[HARV_MAX];
uint32_t harv_count = 0;

static uint32_t mix32(uint32_t x)
{
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// the data of transfer i: xorshift32, seeded from loop_seed and i
static void loop_data_seed(uint32_t seed, uint32_t i, uint8_t* p, uint32_t n)
{
  uint32_t s = mix32(seed * 0x9E3779B9U + i);
  if (s == 0) {
    s = 1;
  }
  for (uint32_t k = 0; k < n; k += 4) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    for (uint32_t b = 0; b < 4 && k + b < n; b++) {
      p[k + b] = s >> (8 * b);
    }
  }
}

void loop_data(uint32_t i, uint8_t* p, uint32_t n)
{
  loop_data_seed(loop_seed, i, p, n);
}

// The seed of transfer i (the Au maps 0 like prbs_fill). Always even: in
// octal DTR the OCTOSPI clears address bit 0 (RM0468 25.4.8: "the given
// starting address ... must be even"; on hardware also with DQS on), so an
// odd seed reached the Au as seed - 1.
// The seed goes out as the address, and with DEVSIZE 32 an indirect
// transfer whose address + length passes 0xFFFFFFFF is an invalid access:
// the OCTOSPI sets TEF and never ends the data phase, so the transfer timed
// out (seed 1 transfer 1109269, seed 0xFFFFFFCA). Seeds in the top 1 KB
// get their top bit cleared; all others are unchanged.
uint32_t xfer_seed_of(uint32_t seed, uint32_t i)
{
  uint32_t s = mix32(seed * 0x9E3779B9U + i) & ~1U;
  if (s > 0xFFFFFFFFU - 1024) {
    s &= 0x7FFFFFFFU;
  }
  return s;
}

uint32_t xfer_seed(uint32_t i)
{
  return xfer_seed_of(loop_seed, i);
}

// the data of harvested transfer k: what it sent when it failed
void harvest_fill(uint32_t k, uint8_t* p, uint32_t n)
{
  const Harvested& h = harv[k];
  if (h.prbs) {
    prbs_fill(xfer_seed_of(h.seed, h.i), p, n);
  }
  else {
    loop_data_seed(h.seed, h.i, p, n);
  }
}

// h<seed>:<i> | hp<seed>:<i> | hc | h | h?  (see the top of this file)
void harvest_cmd(const char* a)
{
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
  const char* colon = strchr(a, ':');
  if (!colon || !isdigit((unsigned char)a[0]) || !isdigit((unsigned char)colon[1])) {
    Serial.println("harvest: must be h<seed>:<i>, hp<seed>:<i>, hc or h?");
    return;
  }
  if (harv_count >= HARV_MAX) {
    Serial.println("harvest: list full (" + String(HARV_MAX) + " transfers)");
    return;
  }
  harv[harv_count++] = { (uint32_t)strtoul(a, nullptr, 10), (uint32_t)strtoul(colon + 1, nullptr, 10), prbs };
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


static void pattern_chunk(uint32_t c, uint8_t* t)
{
  if (c < 128) {
    const uint32_t v = c >> 4;          // victim
    const uint32_t V = (c >> 3) & 1;    // its level
    const uint32_t sa = c & 7;          // odd aggressor: line sa, or none if sa == v
    const uint8_t vb = 1u << v;
    const uint8_t sb = sa == v ? 0 : 1u << sa;
    const uint8_t rest = (uint8_t)~(vb | sb);
    const uint8_t hi = V ? 0xFF : 0x00, lo = (uint8_t)~hi; // V and ~V on all lines
    t[0] = (lo & rest) | (hi & sb) | (hi & vb);
    t[1] = (hi & rest) | (lo & sb) | (hi & vb);
    t[2] = lo;
  }
  else {
    const uint32_t v = (c - 128) >> 1;
    const uint8_t P = ((c - 128) & 1) ? 0xFF : 0x00;
    t[0] = P;
    t[1] = P ^ (uint8_t)(1u << v);
    t[2] = P;
  }
}

// bit i (0..126) of PRBS7, x^7 + x^6 + 1, from all ones
static uint8_t prbs7_bit(uint32_t i)
{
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

static void pattern_generic(uint32_t k, uint8_t* p)
{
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
    for (int i = 0; i < 32; i++) { put(0x00); put(0xFF); }
    for (int i = 0; i < 32; i++) { put(0x55); put(0xAA); }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) { put(1u << l); }
    }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) { put((uint8_t)~(1u << l)); }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) { put(0x00); put(1u << l); }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) { put(0xFF); put((uint8_t)~(1u << l)); }
    }
    break;
  default: // 11
    for (int seg = 0; seg < 18; seg++) {
      uint8_t run, last;
      if (seg == 0) { run = 0x00; last = 0xFF; }
      else if (seg == 1) { run = 0xFF; last = 0x00; }
      else if (seg < 10) { run = 0x00; last = 1u << (seg - 2); }
      else { run = 0xFF; last = (uint8_t)~(1u << (seg - 10)); }
      for (int i = 0; i < 13; i++) { put(run); }
      put(last);
    }
    while (at < PAT_LEN) { put(0xFF); }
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


static void context_fill(uint32_t k, uint8_t* p)
{
  static uint8_t real[PAT_LEN];
  loop_data_seed(1, CTX_T, real, PAT_LEN);
  loop_data_seed(0xBAC60000U + k, 0, p, PAT_LEN); // the surroundings
  const uint32_t a = ctx_before >= CTX_BYTE ? 0 : CTX_BYTE - ctx_before;
  const uint32_t b = CTX_BYTE + ctx_after >= PAT_LEN ? PAT_LEN - 1 : CTX_BYTE + ctx_after;
  memcpy(p + a, real + a, b - a + 1);
  if (ctx_ko) {
    const int32_t at = (int32_t)CTX_BYTE + ctx_ko_at;
    if (at >= 0 && at < (int32_t)PAT_LEN) {
      p[at] = real[at] ^ ctx_ko_mask;
    }
  }
}

// "bytes 167..175 real (C7 50 81 FC [01] DB FE 0F AB), byte 168 inverted"
String context_desc()
{
  if (!pat_ctx) {
    return "off (the 12 buffers)";
  }
  static uint8_t real[PAT_LEN];
  loop_data_seed(1, CTX_T, real, PAT_LEN);
  const uint32_t a = ctx_before >= CTX_BYTE ? 0 : CTX_BYTE - ctx_before;
  const uint32_t b = CTX_BYTE + ctx_after >= PAT_LEN ? PAT_LEN - 1 : CTX_BYTE + ctx_after;
  String d = "bytes " + String(a) + ".." + String(b) + " of seed 1 transfer " + String(CTX_T) + " real";
  if (b - a <= 16) {
    d += " (";
    for (uint32_t q = a; q <= b; q++) {
      const char* hx = "0123456789ABCDEF";
      if (q > a) d += " ";
      if (q == CTX_BYTE) d += "[";
      d += hx[real[q] >> 4];
      d += hx[real[q] & 15];
      if (q == CTX_BYTE) d += "]";
    }
    d += ")";
  }
  if (ctx_ko) {
    d += ", byte " + String((int32_t)CTX_BYTE + ctx_ko_at);
    if (ctx_ko_mask == 0xFF) {
      d += " inverted";
    }
    else {
      d += " lines";
      for (uint32_t l = 0; l < 8; l++) {
        if (ctx_ko_mask >> l & 1) {
          d += " IO" + String(l);
        }
      }
      d += " flipped";
    }
  }
  return d;
}

void pattern_fill(uint32_t k, uint8_t* p)
{
  if (pat_ctx) {
    context_fill(k, p);
    return;
  }
  if (k >= 8) {
    pattern_generic(k, p);
    return;
  }
  loop_data(0xC0DE0000U + k, p, PAT_LEN); // pseudo-random background
  p[0] = (uint8_t)~(1u << (k & 7));
  p[1] = 0xFF;
  uint32_t at = 2 + (k & 1);
  for (uint32_t m = 0; m < 84 && at + 3 <= PAT_LEN; m++, at += 3) {
    pattern_chunk((18 * k + m) % PAT_CHUNKS, p + at);
  }
}
