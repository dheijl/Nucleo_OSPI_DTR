// The Au's OCTOSPI protocol (au_ospi.h).

#include "au_ospi.h"
#include "ospi_host.h"
#include <string.h>

namespace au {

Config cfg;

static bool need_warmup = true;
static uint8_t warmup_buf[WARMUP_MAX]; // the warmup's data is thrown away

// the opcodes for ospi::cfg.lines and ospi::cfg.sdr (see au_ospi.h)

// Opcode of a normal write (Nucleo -> Au) for the current line count and
// data mode; + LOOP gives the loop write.
static uint8_t write_op()
{
  if (ospi::cfg.sdr) {
    return ospi::cfg.lines == 8 ? 0x82 : ospi::cfg.lines == 4 ? 0x32 : 0x02;
  }
  return ospi::cfg.lines == 8 ? 0x8E : ospi::cfg.lines == 4 ? 0x3E : 0x0E;
}

// Opcode of a normal read (Au -> Nucleo) for the current line count and
// data mode; + LOOP gives the loop read.
static uint8_t read_op()
{
  if (ospi::cfg.sdr) {
    return ospi::cfg.lines == 8 ? 0x8B : ospi::cfg.lines == 4 ? 0x6B : 0x03;
  }
  return ospi::cfg.lines == 8 ? 0x8D : ospi::cfg.lines == 4 ? 0x6D : 0x0D;
}

// Opcode of a PRBS write: 0xA0 (DTR) or 0xE0 (SDR) with the line count in
// the low nibble. The seed goes in the address phase.
static uint8_t prbs_write_op() { return (ospi::cfg.sdr ? 0xE0 : 0xA0) | ospi::cfg.lines; }

// Opcode of a PRBS read: 0xB0 (DTR) or 0xF0 (SDR) with the line count in
// the low nibble. The seed goes in the address phase.
static uint8_t prbs_read_op() { return (ospi::cfg.sdr ? 0xF0 : 0xB0) | ospi::cfg.lines; }

// Opcode of a status read: 0xC0 (DTR) or 0x50 (SDR) with the line count in
// the low nibble. No address.
static uint8_t status_op() { return (ospi::cfg.sdr ? 0x50 : 0xC0) | ospi::cfg.lines; }
constexpr uint8_t LOOP = 0x10; // loop opcode = normal opcode + LOOP

// Whether reads sample the data on DQS: as cfg.dqs, but never with SDR
// data (the Au protocol uses DQS for DTR reads only).
static bool dqs() { return cfg.dqs && !ospi::cfg.sdr; }

// extra bytes at the end of a write (the Au needs one more CLK cycle; 1 byte
// is at least one cycle on any width, 2 keep octal DTR lengths even)
uint32_t write_pad()
{
  return ospi::cfg.lines == 8 && !ospi::cfg.sdr ? 2 : 1;
}

// Marks a warmup read as pending, so the next warmup() does one. Call it
// after every setup change (clock, lines, dummy cycles, DQS, delay block).
void request_warmup()
{
  need_warmup = true;
}

// Does the pending throwaway read (loop or normal opcode), if any, and
// clears the request. A failed read is aborted and not reported, but stays
// pending, so the next warmup() tries again. At most WARMUP_MAX bytes.
void warmup(bool loop)
{
  if (need_warmup && cfg.warmup_bytes) {
    const uint32_t n = cfg.warmup_bytes < WARMUP_MAX ? cfg.warmup_bytes : WARMUP_MAX;
    if (!(ospi::command(read_op() + (loop ? LOOP : 0), cfg.dummy, n, dqs())
          && ospi::receive(warmup_buf))) {
      ospi::abort();
      return; // still pending
    }
  }
  need_warmup = false;
}

// Normal read: n bytes from the Au's transmit buffer into data.
// False if the command or the data phase failed (the caller aborts).
bool read(uint8_t* data, uint32_t n)
{
  return ospi::command(read_op(), cfg.dummy, n, dqs())
    && ospi::receive(data);
}

// Normal write: sends n bytes plus write_pad() padding bytes, which data
// must also hold. False if the transfer failed (the caller aborts).
bool write(const uint8_t* data, uint32_t n)
{
  return ospi::command(write_op(), 0, n + write_pad(), false)
    && ospi::transmit(data);
}

// As write, with the loop opcode: the Au stores the data for loop_read but
// doesn't echo it to its serial port.
bool loop_write(const uint8_t* data, uint32_t n)
{
  return ospi::command(write_op() + LOOP, 0, n + write_pad(), false)
    && ospi::transmit(data);
}

// Reads back n bytes of what the last write stored in the Au. data is zeroed
// first, so old contents can't pass for received data.
// no-tree-loop-distribute-patterns: else GCC turns the zero loop back into memset
__attribute__((optimize("no-tree-loop-distribute-patterns")))
bool loop_read(uint8_t* data, uint32_t n)
{
  // zeroed 32 bytes per loop in 64-bit stores if data is 8-byte aligned (the
  // test buffers are), else word by word (newlib-nano's memset is a byte
  // loop; the 32-bit loop took ~5.6 us per 4 KB, 2026-12-13)
  uint32_t k = 0;
  if (((uintptr_t)data & 7U) == 0) {
    uint64_t* q = (uint64_t*)__builtin_assume_aligned(data, 8);
    for (; k + 32 <= n; k += 32, q += 4) {
      q[0] = 0;
      q[1] = 0;
      q[2] = 0;
      q[3] = 0;
    }
  }
  const uint32_t z = 0;
  for (; k + 4 <= n; k += 4) {
    memcpy(data + k, &z, 4);
  }
  for (; k < n; k++) {
    data[k] = 0;
  }
  return ospi::command(read_op() + LOOP, cfg.dummy, n, dqs())
    && ospi::receive(data);
}

// ------------------------------------------------------------- PRBS
// 8 steps of a right-shifting Galois LFSR = (s >> 8) ^ (8 steps of the low
// byte alone), hence the table.
constexpr uint32_t PRBS_TAPS = 0x80200003;
static uint32_t prbs_tab[256];
// prbs_out[j][v] / prbs_next[j][v]: the word / the state for the state
// v << 8j. 8 KB.
static uint32_t prbs_out[4][256], prbs_next[4][256];

// Advances the LFSR state s by 8 steps (one output byte), bit by bit.
// The reference definition: prbs_init builds and checks the tables with it.
static uint32_t prbs_step8_slow(uint32_t s)
{
  for (int k = 0; k < 8; k++) {
    s = (s >> 1) ^ ((s & 1) ? PRBS_TAPS : 0);
  }
  return s;
}

// Builds the PRBS tables, then checks them, prbs_fill and prbs_equal against
// the bit-by-bit definition. False if anything differs.
bool prbs_init()
{
  for (uint32_t v = 0; v < 256; v++) {
    prbs_tab[v] = prbs_step8_slow(v);
    for (uint32_t j = 0; j < 4; j++) {
      uint32_t s = v << (8 * j), w = 0;
      for (uint32_t k = 0; k < 4; k++) {
        w |= (s & 0xFF) << (8 * k);
        s = prbs_step8_slow(s);
      }
      prbs_out[j][v] = w;
      prbs_next[j][v] = s;
    }
  }
  uint32_t a = 0x12345678, b = a;
  for (int k = 0; k < 4096; k++) {
    a = prbs_step8_slow(a);
    b = (b >> 8) ^ prbs_tab[b & 0xFF];
    if (a != b) {
      return false;
    }
  }
  // the word-at-a-time prbs_fill / prbs_equal against the byte steps, a few
  // seeds, 67 bytes (16 words + a 3-byte tail), from an odd address
  uint8_t buf[68];
  const uint32_t seeds[] = { 0x12345678, 0xFFFFFFFF, 0x80000000, 0x00000002, 0xDEADBEEE };
  for (uint32_t seed : seeds) {
    prbs_fill(seed, buf + 1, 67);
    uint32_t s = seed;
    for (int k = 0; k < 67; k++) {
      if (buf[1 + k] != (uint8_t)s) {
        return false;
      }
      s = prbs_step8_slow(s);
    }
    if (!prbs_equal(seed, buf + 1, 67)) {
      return false;
    }
  }
  prbs_fill(0x12345678, buf + 1, 11);
  if (!prbs_equal(0x12345678, buf + 1, 11)) {
    return false;
  }
  buf[1 + 10] ^= 0x40; // a wrong byte in the tail ...
  if (prbs_equal(0x12345678, buf + 1, 11)) {
    return false;
  }
  buf[1 + 10] ^= 0x40;
  buf[1 + 5] ^= 0x01; // ... and in a word
  return !prbs_equal(0x12345678, buf + 1, 11);
}

// 4 bytes at a time. The LFSR is linear over GF(2): the next 4 output
// bytes (as a little-endian word) and the state 32 steps on are each the
// XOR of one table entry per byte of the state, so the 8 loads don't wait
// for each other (the byte-step chain shift -> load -> xor did: 37.3 us
// fill / 43.1 us check per 4 KB with -O2, STEPS:, 2026-12-09).
// prbs_out / prbs_next: see prbs_init (built there) and prbs_word.

// Returns the next 4 PRBS bytes as a little-endian word and advances the
// state s by 32 steps, using the prbs_out / prbs_next tables.
static inline uint32_t prbs_word(uint32_t& s)
{
  const uint32_t b0 = s & 0xFF, b1 = (s >> 8) & 0xFF, b2 = (s >> 16) & 0xFF, b3 = s >> 24;
  const uint32_t w = prbs_out[0][b0] ^ prbs_out[1][b1] ^ prbs_out[2][b2] ^ prbs_out[3][b3];
  s = prbs_next[0][b0] ^ prbs_next[1][b1] ^ prbs_next[2][b2] ^ prbs_next[3][b3];
  return w; // little-endian: the first byte is the low one
}

// Writes n bytes of the PRBS of seed (0 = 0xFFFFFFFF) to p, a word at a
// time and the last 0..3 bytes singly. p may be unaligned.
void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n)
{
  uint32_t s = seed ? seed : 0xFFFFFFFF;
  uint32_t k = 0;
  for (; k + 4 <= n; k += 4) {
    const uint32_t w = prbs_word(s);
    memcpy(p + k, &w, 4);
  }
  for (; k < n; k++) {
    p[k] = s;
    s = (s >> 8) ^ prbs_tab[s & 0xFF];
  }
}

// True if the n bytes at p are the PRBS of seed (0 = 0xFFFFFFFF). Always
// checks all n bytes: the differences are ORed together, no early exit.
bool prbs_equal(uint32_t seed, const uint8_t* p, uint32_t n)
{
  uint32_t s = seed ? seed : 0xFFFFFFFF;
  uint32_t k = 0;
  uint32_t diff = 0;
  for (; k + 4 <= n; k += 4) {
    uint32_t w;
    memcpy(&w, p + k, 4);
    diff |= w ^ prbs_word(s);
  }
  for (; k < n; k++) {
    diff |= (uint8_t)(p[k] ^ s);
    s = (s >> 8) ^ prbs_tab[s & 0xFF];
  }
  return diff == 0;
}

// Returns s made usable as a PRBS seed: bit 0 cleared, and the top bit too
// when s is in the last 64 KB of the address range (au_ospi.h).
// Odd seeds reached the Au as seed - 1; seed 0xFFFFFFCA (seed 1 transfer
// 1109269) timed out at 256 bytes.
uint32_t valid_seed(uint32_t s)
{
  s &= ~1U;
  if (s > 0xFFFFFFFFU - 65536) {
    s &= 0x7FFFFFFFU;
  }
  return s;
}

// PRBS read: the Au generates n bytes from seed (sent as the address).
// Only receives them into data; check them with prbs_equal.
bool prbs_read(uint32_t seed, uint8_t* data, uint32_t n)
{
  return ospi::command(prbs_read_op(), cfg.dummy, n, dqs(), true, seed)
    && ospi::receive(data);
}

// PRBS write: sends n bytes plus padding, which the Au compares with the
// PRBS of seed. data must hold that PRBS; read_status gives the result.
bool prbs_write(uint32_t seed, const uint8_t* data, uint32_t n)
{
  return ospi::command(prbs_write_op(), 0, n + write_pad(), false, true, seed)
    && ospi::transmit(data);
}

// ------------------------------------------------------------- status
// Reads a big-endian 32-bit value from the 4 bytes at p (the byte order of
// the Au's status).
static uint32_t be32(const uint8_t* p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }

// Reads a big-endian 16-bit value from the 2 bytes at p (the byte order of
// the Au's status).
static uint32_t be16(const uint8_t* p) { return p[0] << 8 | p[1]; }

// One status read of STATUS_LEN bytes into b. False if the transfer failed
// (it is then aborted) or the marker byte b[11] isn't 0x5A.
static bool status_read_raw(uint8_t* b)
{
  memset(b, 0, STATUS_LEN);
  bool ok = ospi::command(status_op(), cfg.dummy, STATUS_LEN, dqs())
    && ospi::receive(b);
  if (!ok) {
    ospi::abort();
  }
  return ok && b[11] == 0x5A;
}

// Reads and decodes the Au's status into st, in up to 3 tries; with confirm
// a try only counts if a second read returns the same bytes.
// False if no try succeeded (st is then unchanged).
bool read_status(AuStatus& st, bool confirm)
{
  uint8_t a[STATUS_LEN], b[STATUS_LEN];
  for (int t = 0; t < 3; t++) {
    if (!status_read_raw(a)) {
      continue;
    }
    if (confirm && !(status_read_raw(b) && memcmp(a, b, STATUS_LEN) == 0)) {
      continue;
    }
    st.seed = be32(a);
    st.cnt = be16(a + 4);
    st.bad = be16(a + 6);
    st.first = be16(a + 8);
    st.bits = a[10];
    st.xfers = be32(a + 12);
    st.badx = be32(a + 16);
    memcpy(st.taps, a + 20, 8);
    st.clk_tap = a[28];
    return true;
  }
  return false;
}

// ------------------------------------------------------------- input delay
// Opcode 0xD0: the 32-bit SDR address carries the tap in bits 12..8 and the
// lines in bits 23..16 (bit n = IOn, 0 = all), or with bit 24 set the tap is
// for the Au's CLK input. Bit 0 is not used: the OCTOSPI clears it in octal
// DTR (see valid_seed).
constexpr uint8_t OP_SET_DELAY = 0xD0;

// Sets the Au's input delay to tap (0..31) on the lines in mask (0 = all),
// or on its CLK input with clk. Aborts and returns false on failure.
// SUSPECT: a tap above 31 isn't refused but wraps (32 = tap 0); the same
// goes for set_skew outside -31..31.
bool set_delay(uint32_t tap, uint8_t mask, bool clk)
{
  uint32_t addr = (clk ? 1U << 24 : 0) | (uint32_t)mask << 16 | (tap & 31) << 8;
  bool ok = ospi::command(OP_SET_DELAY, 0, 0, false, true, addr);
  if (!ok) {
    ospi::abort();
  }
  return ok;
}

// The data tap for skew s: s if positive, else 0 (the delay is then on
// CLK, see skew_clk).
uint32_t skew_data(int32_t s) { return s > 0 ? s : 0; }

// The CLK tap for skew s: -s if negative, else 0 (the delay is then on the
// data, see skew_data).
uint32_t skew_clk(int32_t s) { return s < 0 ? -s : 0; }

// Sets the skew s (-31..31) on the Au: the data tap on all lines, then the
// CLK tap. False if either command failed.
bool set_skew(int32_t s)
{
  return set_delay(skew_data(s), 0) && set_delay(skew_clk(s), 0, true);
}

} // namespace au
