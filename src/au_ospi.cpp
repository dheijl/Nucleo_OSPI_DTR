// The Au's side of the protocol (AlchitryAuTests/nucleo_ospi_dtr): opcodes,
// write padding, loop and status reads, PRBS data, input delay taps.

#include "au_ospi.h"
#include <string.h>

// warmup() reads into this (it was rxbuf before the split; the data is
// thrown away)
static uint8_t warmup_buf[196];

uint32_t dummy = 8; // d<n>: = DUMMY in the Au's alchitry_top.sv
bool use_dqs = false; // q<n>: sample the read data on the Au's DQS

uint8_t write_op()
{
  return ospi::cfg.lines == 8 ? 0x8E : ospi::cfg.lines == 4 ? 0x3E : 0x0E;
}
uint8_t read_op()
{
  return ospi::cfg.lines == 8 ? 0x8D : ospi::cfg.lines == 4 ? 0x6D : 0x0D;
}
// extra bytes at the end of a write (the Au needs one more CLK cycle)
uint32_t write_pad()
{
  return ospi::cfg.lines == 8 ? 2 : 1;
}

// The first transfer after a setup (f, l, d, q, k, y, w) has different read
// latency with the delay block on (seen from 75 MHz up, and at 10 MHz with
// DQS), so its READ data is shifted; waiting longer doesn't help, only a transfer
// does. transaction() does one throwaway read first when this is set.
// A 2-byte warmup was enough at 100 and 110 MHz, but not at 10 MHz with DQS
// (q1 k1 y64: line 0 failed with w0 and w2, passed with w196). A full-length
// read costs nothing that matters, once per setup.
bool need_warmup = true;
uint32_t warmup_bytes = 196; // w<n>

// ------------------------------------------------------------- loopback test
// The Au's loop opcodes (its normal opcode + 0x10): a loop write stores the
// data like a write but doesn't echo it to the serial port or touch DRQ; a
// loop read returns what the last write stored.

bool loop_write(uint8_t* data, uint32_t n)
{
  // data must have write_pad() bytes of 0xFF after n
  return ospi::command(write_op() + 0x10, 0, n + write_pad(), false)
    && ospi::transmit(data);
}

bool loop_read(uint8_t* data, uint32_t n)
{
  memset(data, 0, n);
  return ospi::command(read_op() + 0x10, dummy, n, use_dqs)
    && ospi::receive(data);
}

// throwaway read after a setup (see need_warmup)
void warmup()
{
  if (need_warmup && warmup_bytes) {
    if (!(ospi::command(read_op() + 0x10, dummy, warmup_bytes, use_dqs)
          && ospi::receive(warmup_buf))) {
      ospi::abort();
    }
  }
  need_warmup = false;
}

// ------------------------------------------------------------- PRBS tests
// The Au's PRBS data (its README, "PRBS"): a 32-bit Galois LFSR, mask
// 0x80200003, seed 0 = 0xFFFFFFFF; each byte is the low byte of the state,
// then the state advances 8 steps. 8 steps of a right-shifting Galois LFSR
// = (s >> 8) ^ (8 steps of the low byte alone), hence the table.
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
bool prbs_selftest()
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

uint8_t prbs_write_op() { return 0xA0 | ospi::cfg.lines; }
uint8_t prbs_read_op() { return 0xB0 | ospi::cfg.lines; }
uint8_t status_op() { return 0xC0 | ospi::cfg.lines; }


static uint32_t be32(const uint8_t* p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint32_t be16(const uint8_t* p) { return p[0] << 8 | p[1]; }

// one status read; false if the transfer failed or the marker is wrong
static bool status_read_raw(uint8_t* b)
{
  memset(b, 0, STATUS_LEN);
  bool ok = ospi::command(status_op(), dummy, STATUS_LEN, use_dqs)
    && ospi::receive(b);
  if (!ok) {
    ospi::abort();
  }
  return ok && b[11] == 0x5A;
}

// Read the status (up to 3 tries). With confirm, two reads in a row must
// return the same bytes: the status travels over the same bus, and a read
// error in it must not be taken for a write error.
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

// Au input delay (opcode 0xD0): the 32-bit SDR address carries the tap in
// bits 12..8 and the lines in bits 23..16 (bit n = IOn, 0 = all), or with
// bit 24 set the tap is for the Au's CLK input. Bit 0 is not used: the
// OCTOSPI clears it in octal DTR (see xfer_seed). The Au loads the taps once
// NCS is high again. Delaying the data makes the Au sample earlier in each
// transfer, delaying CLK later (and its read data goes out later too).
constexpr uint8_t OP_SET_DELAY = 0xD0;

bool au_set_delay(uint32_t tap, uint8_t mask, bool clk)
{
  uint32_t addr = (clk ? 1U << 24 : 0) | (uint32_t)mask << 16 | (tap & 31) << 8;
  bool ok = ospi::command(OP_SET_DELAY, 0, 0, false, true, addr);
  if (!ok) {
    ospi::abort();
  }
  return ok;
}

// Skew s = data tap - CLK tap, -31..31: s >= 0 is data tap s with CLK at 0,
// s < 0 is CLK tap -s with the data at 0. Larger s = earlier sampling.
uint32_t skew_data(int32_t s) { return s > 0 ? s : 0; }
uint32_t skew_clk(int32_t s) { return s < 0 ? -s : 0; }

bool au_set_skew(int32_t s)
{
  return au_set_delay(skew_data(s), 0) && au_set_delay(skew_clk(s), 0, true);
}
