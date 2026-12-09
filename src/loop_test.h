// The r<n> runs (loop_test.cpp).
#pragma once
#include <Arduino.h>
#include "au_ospi.h"

// bytes per transfer (n<n>): at most MAX_LEN; the buffers also hold the
// write padding. The loop modes (m0, m3, ch<n>) are limited to
// au::LOOP_MAX (the Au's loop buffer, = MAX_LEN now), PRBS reads/writes are not.
constexpr uint32_t MAX_LEN = 4096;
constexpr uint32_t BUF_LEN = MAX_LEN + au::MAX_PAD;
extern uint8_t txbuf[BUF_LEN];
extern uint8_t rxbuf[BUF_LEN];
extern uint8_t rxbuf2[BUF_LEN]; // loopback: second read after an error

enum LoopMode : uint32_t { MODE_LOOP = 0, MODE_PRBS_READ = 1, MODE_PRBS_WRITE = 2, MODE_LOOP_PRBS = 3 };
extern const char* const mode_names[];

// the run settings
struct RunConfig {
  uint32_t len = 256;        // n<n>: bytes per transfer, even, 2..MAX_LEN (loop modes ..au::LOOP_MAX)
  uint32_t seed = 1;         // z<n>: transfer i gets the same data for the same seed and length
  uint32_t only = 0;         // o<n>: repeat transfer n, 0 = off
  bool dump = false;         // v<n>: hex dumps after each error
  uint32_t mode = MODE_LOOP; // m<n>
};
extern RunConfig run_cfg;

// the PRBS seed of transfer i with run_cfg.seed (xfer_seed_of)
uint32_t xfer_seed(uint32_t i);

// what was wrong with a transfer (the kind in the ERR line)
enum class Kind : uint8_t { None, Read, Write, Read2, Seed, Status, Xfer };

// PRBS write of seed's data (filled into txbuf, n bytes), then the Au's
// status (st): Ok, Xfer (the transfer failed; not aborted yet), Unknown (no
// two status reads agreed), Seed (the Au checked another seed: address
// phase or opcode wrong), Bad (st has the bad bytes and bits). A first
// status read that looks wrong is only believed when two more agree.
enum class WriteCheck : uint8_t { Ok, Xfer, Unknown, Seed, Bad };
WriteCheck prbs_write_checked(uint32_t seed, uint32_t n, au::AuStatus& st);

void report_xfer(uint32_t i);
Kind xfer_prbs_read(uint32_t i, uint32_t n, bool quiet);
void loop_run(uint32_t count);
