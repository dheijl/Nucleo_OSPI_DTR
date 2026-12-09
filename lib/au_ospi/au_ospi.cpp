// The Au's OCTOSPI protocol (au_ospi.h).

#include "au_ospi.h"
#include <string.h>

namespace au {

Config cfg;

static bool need_warmup = true;
static uint8_t warmup_buf[WARMUP_MAX]; // the warmup's data is thrown away

static uint8_t write_op()
{
  return ospi::cfg.lines == 8 ? 0x8E : ospi::cfg.lines == 4 ? 0x3E : 0x0E;
}
static uint8_t read_op()
{
  return ospi::cfg.lines == 8 ? 0x8D : ospi::cfg.lines == 4 ? 0x6D : 0x0D;
}
static uint8_t prbs_write_op() { return 0xA0 | ospi::cfg.lines; }
static uint8_t prbs_read_op() { return 0xB0 | ospi::cfg.lines; }
static uint8_t status_op() { return 0xC0 | ospi::cfg.lines; }
constexpr uint8_t LOOP = 0x10; // loop opcode = normal opcode + LOOP

// extra bytes at the end of a write (the Au needs one more CLK cycle)
uint32_t write_pad()
{
  return ospi::cfg.lines == 8 ? 2 : 1;
}

void request_warmup()
{
  need_warmup = true;
}

void warmup(bool loop)
{
  if (need_warmup && cfg.warmup_bytes) {
    if (!(ospi::command(read_op() + (loop ? LOOP : 0), cfg.dummy, cfg.warmup_bytes, cfg.dqs)
          && ospi::receive(warmup_buf))) {
      ospi::abort();
    }
  }
  need_warmup = false;
}

bool read(uint8_t* data, uint32_t n)
{
  return ospi::command(read_op(), cfg.dummy, n, cfg.dqs)
    && ospi::receive(data);
}

bool write(const uint8_t* data, uint32_t n)
{
  return ospi::command(write_op(), 0, n + write_pad(), false)
    && ospi::transmit(data);
}

bool loop_write(const uint8_t* data, uint32_t n)
{
  return ospi::command(write_op() + LOOP, 0, n + write_pad(), false)
    && ospi::transmit(data);
}

bool loop_read(uint8_t* data, uint32_t n)
{
  memset(data, 0, n);
  return ospi::command(read_op() + LOOP, cfg.dummy, n, cfg.dqs)
    && ospi::receive(data);
}

// ------------------------------------------------------------- PRBS
// 8 steps of a right-shifting Galois LFSR = (s >> 8) ^ (8 steps of the low
// byte alone), hence the table.
constexpr uint32_t PRBS_TAPS = 0x80200003;
static uint32_t prbs_tab[256];

static uint32_t prbs_step8_slow(uint32_t s)
{
  for (int k = 0; k < 8; k++) {
    s = (s >> 1) ^ ((s & 1) ? PRBS_TAPS : 0);
  }
  return s;
}

// builds the table, then checks it against the bit-by-bit definition
bool prbs_init()
{
  for (uint32_t v = 0; v < 256; v++) {
    prbs_tab[v] = prbs_step8_slow(v);
  }
  uint32_t a = 0x12345678, b = a;
  for (int k = 0; k < 4096; k++) {
    a = prbs_step8_slow(a);
    b = (b >> 8) ^ prbs_tab[b & 0xFF];
    if (a != b) {
      return false;
    }
  }
  return true;
}

void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n)
{
  uint32_t s = seed ? seed : 0xFFFFFFFF;
  for (uint32_t k = 0; k < n; k++) {
    p[k] = s;
    s = (s >> 8) ^ prbs_tab[s & 0xFF];
  }
}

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

bool prbs_read(uint32_t seed, uint8_t* data, uint32_t n)
{
  return ospi::command(prbs_read_op(), cfg.dummy, n, cfg.dqs, true, seed)
    && ospi::receive(data);
}

bool prbs_write(uint32_t seed, const uint8_t* data, uint32_t n)
{
  return ospi::command(prbs_write_op(), 0, n + write_pad(), false, true, seed)
    && ospi::transmit(data);
}

// ------------------------------------------------------------- status
static uint32_t be32(const uint8_t* p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint32_t be16(const uint8_t* p) { return p[0] << 8 | p[1]; }

// one status read; false if the transfer failed or the marker is wrong
static bool status_read_raw(uint8_t* b)
{
  memset(b, 0, STATUS_LEN);
  bool ok = ospi::command(status_op(), cfg.dummy, STATUS_LEN, cfg.dqs)
    && ospi::receive(b);
  if (!ok) {
    ospi::abort();
  }
  return ok && b[11] == 0x5A;
}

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

bool set_delay(uint32_t tap, uint8_t mask, bool clk)
{
  uint32_t addr = (clk ? 1U << 24 : 0) | (uint32_t)mask << 16 | (tap & 31) << 8;
  bool ok = ospi::command(OP_SET_DELAY, 0, 0, false, true, addr);
  if (!ok) {
    ospi::abort();
  }
  return ok;
}

uint32_t skew_data(int32_t s) { return s > 0 ? s : 0; }
uint32_t skew_clk(int32_t s) { return s < 0 ? -s : 0; }

bool set_skew(int32_t s)
{
  return set_delay(skew_data(s), 0) && set_delay(skew_clk(s), 0, true);
}

} // namespace au
