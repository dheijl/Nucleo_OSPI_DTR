// The Au's side of the protocol (au_ospi.cpp).
#pragma once
#include "ospi_host.h"

// Transaction format: 8-bit SDR instruction on 1 line, no address (except
// the PRBS opcodes: a 32-bit SDR seed on 1 line), dummy cycles only before
// read data, DTR data on `lines` lines. The opcode gives the width (made-up
// opcodes, different from Nucleo_OSPI's SDR ones):
//                    1 line  4 lines  8 lines
// write (-> Au)       0x0E    0x3E     0x8E
// read  (Au ->)       0x0D    0x6D     0x8D  (see write_op/read_op)
// loop write/read     normal opcode + 0x10
// PRBS write          0xA1    0xA4     0xA8  (+ seed)
// PRBS read           0xB1    0xB4     0xB8  (+ seed)
// status read         0xC1    0xC4     0xC8
// set Au input delay  0xD0 (+ tap and line mask, no data)

// The Au's read format (Nucleo commands d<n>, q<n>): dummy cycles before
// the read data (must equal DUMMY in the Au's alchitry_top.sv, 8) and DQS
extern uint32_t dummy;
extern bool use_dqs;

uint8_t write_op();
uint8_t read_op();
uint32_t write_pad();
uint8_t prbs_write_op();
uint8_t prbs_read_op();
uint8_t status_op();

// throwaway read after a setup (see need_warmup in au_ospi.cpp)
extern bool need_warmup;
extern uint32_t warmup_bytes;
void warmup();

bool loop_write(uint8_t* data, uint32_t n);
bool loop_read(uint8_t* data, uint32_t n);

bool prbs_selftest();
void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n);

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
bool read_status(AuStatus& st, bool confirm);

bool au_set_delay(uint32_t tap, uint8_t mask, bool clk = false);
uint32_t skew_data(int32_t s);
uint32_t skew_clk(int32_t s);
bool au_set_skew(int32_t s);
