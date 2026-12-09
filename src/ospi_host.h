// OCTOSPI1 host side (ospi_host.cpp): settings, the command and data phases,
// FIFO stall counters and data phase timing.
#pragma once
#include <Arduino.h>

// Bring-up starts slow (README.md, "Bring-up order").
constexpr uint32_t START_CLK_MHZ = 10;

extern OSPI_HandleTypeDef hospi;

// Where the last OCTOSPI transfer failed, for report_xfer: the step, the
// OCTOSPI's SR at that moment (BUSY, FLEVEL, FTF, TCF, TEF), bytes done of
// the data phase, and ms since the step started.
struct OspiFail {
  const char* step;
  uint32_t sr;
  uint32_t done;
  uint32_t len;
  uint32_t ms;
};
extern OspiFail ospi_fail;

// bus settings (l, d, q, y, k; set_clk applies y and k)
extern uint32_t clk_mhz;
extern uint32_t lines;
extern uint32_t dummy;
extern bool use_dqs;
extern uint32_t dly_setting;
extern uint32_t dly_tap;

// u<n>: how the data phase uses the OCTOSPI FIFO: u0 = HAL_OSPI_Transmit /
// HAL_OSPI_Receive (one byte per access, with a timeout check per byte),
// u1 = 32-bit accesses by the CPU, u2 = MDMA (see ospi_transmit /
// ospi_receive), u3 = MDMA with a quiet wait (see mdma_quiet_wait)
enum FillMode : uint32_t { FILL_HAL = 0, FILL_CPU = 1, FILL_MDMA = 2, FILL_MDMA_QUIET = 3 };
extern uint32_t fill_mode;
extern const char* const fill_names[];
// MDMA settings (b, x, a; see ospi_host.cpp)
extern uint32_t mdma_burst;
extern const char* const burst_names[];
extern uint32_t mdma_rd_req;
extern uint32_t mdma_tail_mode;
extern const char* const tail_names[];

// FIFO stall counters (see ospi_host.cpp); r<n> resets and prints them
extern uint32_t fifo_empty_events, fifo_empty_xfers;
extern uint32_t fifo_full_events, fifo_full_xfers;

// u1/u2/u3 data phase timing with the DWT cycle counter (no bus access, so it
// doesn't disturb the MDMA like the SR sampling may): measured = from just
// before the start (write: DMAEN set; read: AR/IR rewritten) until TC is
// seen (reads: TC itself, even when the MDMA is still emptying the FIFO); ideal =
// the bus cycles at clk_mhz (8 SDR instruction cycles, the dummy cycles on
// reads, the data at 2 x lines bits per cycle); excess = measured - ideal,
// in CPU cycles. The smallest excess is the fixed overhead (start latency,
// end detection); more than that = CLK stopped (FIFO empty/full) or late
// end detection. r<n> resets and prints them (TIME: line).
struct PhaseTime {
  uint32_t count;
  int64_t sum;    // of the excess
  int32_t min, max;
  uint32_t ideal; // of the last one
};
extern PhaseTime time_wr, time_rd;
void time_reset();

void init_pins();
bool set_clk(uint32_t mhz, bool quiet = false);
bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
              bool has_addr = false, uint32_t addr = 0);
// data phase of the command just sent (ospi_cmd): DLR + 1 bytes
bool ospi_transmit(const uint8_t* data);
bool ospi_receive(uint8_t* data);
