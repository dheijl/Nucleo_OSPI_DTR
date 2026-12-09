// The r<n> runs (loop_test.cpp).
#pragma once
#include <Arduino.h>

// 256 bytes + the write padding (2 bytes on 8 lines)
extern uint8_t txbuf[260];
extern uint8_t rxbuf[260];
extern uint8_t rxbuf2[260];

extern uint32_t loop_only; // o<n>
extern bool loop_dump;     // v<n>
enum LoopMode : uint32_t { MODE_LOOP = 0, MODE_PRBS_READ = 1, MODE_PRBS_WRITE = 2, MODE_LOOP_PRBS = 3 };
extern uint32_t loop_mode; // m<n>
extern const char* const mode_names[];

void report_xfer(uint32_t i);
const char* xfer_prbs_read(uint32_t i, uint32_t n, bool quiet);
void loop_run(uint32_t count);
