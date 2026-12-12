// The Alchitry Au's OCTOSPI protocol (AlchitryAuTests/nucleo_ospi_dtr), on
// top of ospi_host: opcodes, write padding, normal / loop / PRBS transfers,
// the status read and the Au's input delay taps. No Arduino, no printing.
//
// Transaction format: 8-bit SDR instruction on 1 line, no address (except
// the PRBS opcodes: a 32-bit SDR seed on 1 line), dummy cycles only before
// read data, DTR data (or with ospi::cfg.sdr SDR data) on ospi::cfg.lines
// lines. The opcode gives the width and the data mode (made-up DTR
// opcodes; the SDR ones are Nucleo_OSPI's, plus PRBS and status):
//                    DTR data                 SDR data
//                    1 line  4 lines  8 lines  1 line  4 lines  8 lines
// write (-> Au)       0x0E    0x3E     0x8E     0x02    0x32     0x82
// read  (Au ->)       0x0D    0x6D     0x8D     0x03    0x6B     0x8B
// loop write/read     normal opcode + 0x10
// PRBS write          0xA1    0xA4     0xA8     0xE1    0xE4     0xE8  (+ seed)
// PRBS read           0xB1    0xB4     0xB8     0xF1    0xF4     0xF8  (+ seed)
// status read         0xC1    0xC4     0xC8     0x51    0x54     0x58
// set Au input delay  0xD0 (+ tap and line mask, no data; both modes)
// An Au bitstream from before 2026-12-11 knows only the DTR opcodes: SDR
// transfers then read 0xFF and status reads fail.
//
// Writes send write_pad() bytes more than the data (1, or 2 on 8 lines DTR
// to keep the length even): the Au stores each data cycle at the falling
// edge after it, so it needs one more cycle after the last data. The
// caller's buffer must hold write_pad() bytes of 0xFF after the n data bytes.
// cfg.dqs is ignored with SDR data (reads never use DQS then).
//
// On a failed transfer the functions return false and leave ospi::abort()
// to the caller (except warmup, read_status and set_delay, which abort
// themselves).
#pragma once
#include "ospi_host.h"

namespace au {

constexpr uint32_t MAX_PAD = 2;      // the most write_pad() returns
constexpr uint32_t WARMUP_MAX = 196; // the most warmup bytes
// the Au's loop buffer: loop reads return at most this many bytes of the
// last write (beyond it they wrap around); PRBS reads and writes have no
// such limit. 4096 since the Au design of 2026-12-09 (block RAM; before:
// 256, an older bitstream wraps loop reads at 256)
constexpr uint32_t LOOP_MAX = 4096;

struct Config {
  // dummy cycles before read data: must equal DUMMY in the Au's
  // alchitry_top.sv (8), or every read is shifted
  uint32_t dummy = 8;
  bool dqs = false;              // sample read data on the Au's DQS
  uint32_t warmup_bytes = 196;   // even, 0..WARMUP_MAX; 0 = no warmup read
};
extern Config cfg;

uint32_t write_pad();

// The first transfer after a setup change (clock, lines, dummy cycles, DQS,
// delay block, warmup length) has different read latency with the delay
// block on (seen from 75 MHz up, and at 10 MHz with DQS), so its read data
// is shifted; waiting longer doesn't help, only a transfer does.
// request_warmup() after such a change makes the next warmup() do one
// throwaway read of cfg.warmup_bytes. A 2-byte warmup was enough at 100 and
// 110 MHz, but not at 10 MHz with DQS (q1 k1 y64: the first transfer failed
// with 0 and 2 bytes, passed with 196). A full-length read costs nothing
// that matters, once per setup. Pending after power-up.
void request_warmup();
// The throwaway read if one is pending: a loop read (loop true) or a normal
// read. If it fails it stays pending for the next call.
void warmup(bool loop = true);

// Normal read / write: the Au returns its transmit buffer (then 0xFF), and
// stores a write in its receive buffer (256 bytes; the loop buffer gets
// LOOP_MAX) and echoes it on
// its serial port.
bool read(uint8_t* data, uint32_t n);
bool write(const uint8_t* data, uint32_t n);
// Loop write / read (normal opcode + 0x10): a loop write stores the data
// like a write but doesn't echo it to the serial port or touch DRQ; a loop
// read returns what the last write stored (zeroes data first).
bool loop_write(const uint8_t* data, uint32_t n);
bool loop_read(uint8_t* data, uint32_t n);

// The Au's PRBS data (its README, "PRBS"): a 32-bit Galois LFSR, mask
// 0x80200003, seed 0 = 0xFFFFFFFF; each byte is the low byte of the state,
// then the state advances 8 steps. prbs_init builds the table and checks it
// (false: the table is wrong); prbs_fill needs it.
bool prbs_init();
void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n);
// p[0..n) == the PRBS of seed, generated on the fly (no buffer, no memcmp)
bool prbs_equal(uint32_t seed, const uint8_t* p, uint32_t n);
// A seed the bus and the Au can use: even (in octal DTR the OCTOSPI clears
// address bit 0, RM0468 25.4.8, also with DQS on; kept even in SDR too, so a
// run's seeds don't depend on the mode), and not in the top 64 KB
// (with DEVSIZE 32 an address + length past 0xFFFFFFFF is an invalid
// access: TEF, and the data phase never ends). Top bit cleared there.
// 64 KB = the longest PRBS write the Au can check (16-bit count); was 1 KB
// up to 256-byte transfers (none of the harvested PRBS transfers lies in
// between, so their data is unchanged).
uint32_t valid_seed(uint32_t s);
// PRBS read: the Au sends n bytes of the PRBS of seed. PRBS write: the Au
// compares the n bytes with the PRBS of seed (result in read_status).
// seed must be valid_seed().
bool prbs_read(uint32_t seed, uint8_t* data, uint32_t n);
bool prbs_write(uint32_t seed, const uint8_t* data, uint32_t n);

// The Au's status bytes (its README, "Status read")
// 29 bytes, read as 30: octal DTR transfers must have an even length (the
// Au sends 0xFF after the status)
constexpr uint32_t STATUS_LEN = 30;
struct AuStatus {
  uint32_t seed;   // of the last PRBS read or write
  uint32_t cnt;    // last PRBS write: bytes checked
  uint32_t bad;    //   bad bytes
  uint32_t first;  //   first bad byte, 0xFFFF = none
  uint8_t bits;    //   bad bits
  uint32_t xfers;  // PRBS writes so far
  uint32_t badx;   //   with a bad byte
  uint8_t taps[8]; // input delay of IO0..IO7 (0xFF: a bitstream without it)
  uint8_t clk_tap; // CLK input delay (0xFF: a bitstream without it)
};
// Read the status (up to 3 tries). With confirm, two reads in a row must
// return the same bytes: the status travels over the same bus, and a read
// error in it must not be taken for a write error.
bool read_status(AuStatus& st, bool confirm);

// The Au's input delay (IDELAY, 0..31 taps of 78 ps) on the IO lines in
// mask (bit n = IOn, 0 = all), or with clk on its CLK input. Delaying the
// data makes the Au sample earlier in each transfer, delaying CLK later
// (and its read data goes out later too). The Au loads the taps once NCS is
// high again.
bool set_delay(uint32_t tap, uint8_t mask, bool clk = false);
// Skew s = data tap - CLK tap, -31..31: s >= 0 is data tap s with CLK at 0,
// s < 0 is CLK tap -s with the data at 0. Larger s = earlier sampling.
uint32_t skew_data(int32_t s);
uint32_t skew_clk(int32_t s);
bool set_skew(int32_t s); // all lines

} // namespace au
