// Test data (test_data.cpp).
#pragma once
#include <Arduino.h>

extern uint32_t loop_len;  // n<n>
extern uint32_t loop_seed; // z<n>
void loop_data(uint32_t i, uint8_t* p, uint32_t n);
uint32_t xfer_seed_of(uint32_t seed, uint32_t i);
uint32_t xfer_seed(uint32_t i);

// Harvesting (h..., ch<n>): random data hits the rare failing switching
// histories only about once in millions of transfers at a good y, but far
// more often just outside the clean window. A run there finds them; their
// transfer numbers (the data follows from seed and number) come back in
// the ERR lines, loop_test.py keeps them and sends them back with h...,
// and ch<n> calibrates with just those transfers (the Au's README, end of
// "PRBS tests and a continuously running clock").
constexpr uint32_t HARV_MAX = 512;
struct Harvested {
  uint32_t seed;
  uint32_t i;
  bool prbs;       // PRBS data of the transfer (m1, m2, m3), else loopback data (m0)
};
extern Harvested harv[HARV_MAX];
extern uint32_t harv_count;
void harvest_fill(uint32_t k, uint8_t* p, uint32_t n);
void harvest_cmd(const char* a);

// crafted read-calibration patterns (cp<n>) and the real context (g...)
constexpr uint32_t PAT_VARIANTS = 12;
constexpr uint32_t PAT_LEN = 256;
constexpr uint32_t CTX_VARIANTS = 4;
extern bool pat_ctx;
extern uint32_t ctx_before;
extern uint32_t ctx_after;
extern bool ctx_ko;
extern int32_t ctx_ko_at;
extern uint8_t ctx_ko_mask;
void pattern_fill(uint32_t k, uint8_t* p);
String context_desc();
