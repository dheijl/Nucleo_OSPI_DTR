// Test data (test_data.cpp).
#pragma once
#include <Arduino.h>

// the loopback data of transfer i (m0) for seed
void loop_data(uint32_t seed, uint32_t i, uint8_t* p, uint32_t n);
// the PRBS seed of transfer i (m1, m2, m3) for seed
uint32_t xfer_seed_of(uint32_t seed, uint32_t i);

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
struct ContextConfig {
  bool on = false;        // g...: cp<n> reads real context instead of the 12 buffers
  uint32_t before = 0;    //   real bytes before byte 171
  uint32_t after = 0;     //   and after it
  bool ko = false;        //   one context byte inverted:
  int32_t ko_at = 0;      //   at 171 + this
  uint8_t ko_mask = 0xFF; //   these bits of it (XOR)
};
extern ContextConfig ctx_cfg;
// buffer k of cp<n> (PAT_LEN bytes); seed: that of the pseudo-random background
void pattern_fill(uint32_t k, uint8_t* p, uint32_t seed);
String context_desc();
void context_cmd(const char* a); // g...: set ctx_cfg, print it
