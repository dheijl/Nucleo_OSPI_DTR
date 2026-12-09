// Calibration (calibrate.cpp).
#pragma once
#include <Arduino.h>

enum CalSource { CAL_PRBS, CAL_PATTERN, CAL_HARVEST }; // c, cp, ch
void calibrate(uint32_t per_y, CalSource src);
void calibrate_write(uint32_t per_s, bool harvested);
void set_input_delay(const char* arg, bool clk);
