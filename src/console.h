// Serial output helpers (main.cpp).
#pragma once
#include <Arduino.h>

void print_settings();
const char *data_mode_name(); // "DTR", "SDR" or "SDR with sample shift" (s<n>)
// ospi::set_clk with the messages (and the settings unless quiet)
bool set_clk(uint32_t mhz, bool quiet = false);
// names of the u<n>, b<n> and a<n> settings
extern const char *const fill_names[];
extern const char *const burst_names[];
extern const char *const tail_names[];
void print_hex(uint8_t x);
void print_hex32(uint32_t x);
void print_bytes(const char *prefix, const uint8_t *p,
                 uint32_t n); // <prefix><hex>, newline
bool stop_requested();        // a character received (drained): stop a run
