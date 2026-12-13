// OCTOSPI1 host driver for the STM32H723: an 8-bit SDR instruction on IO0,
// an optional 32-bit SDR address on IO0, dummy cycles, then DTR (or, with
// Config::sdr, SDR) data on 1, 4 or 8 lines, optionally with DQS. It knows
// nothing about the device's opcodes or data (that is au_ospi in
// Nucleo_OSPI_DTR).
//
// HAL and CMSIS only: no Arduino, no printing. Failures come back as return
// values; last_failure() and hal_error() say what went wrong.
//
// Fixed choices (ospi_host.cpp): OCTOSPIM port 1 (CLK, NCS, DQS, IO0..IO7);
// kernel clock PLL2R = 2 x CLK, prescaler 2, so any whole MHz; DTR data:
// DHQC on and no sample shift; SDR data: DHQC off, sample shift as
// Config::sshift; FIFO threshold 16 bytes; DEVSIZE 32; MDMA channel 0 for
// Access::Mdma / MdmaQuiet; DWT cycle counter for PhaseTime (the application
// enables it).
#pragma once
#include "stm32h7xx.h" // IWYU pragma: keep (GPIO_TypeDef, via stm32h723xx.h)
#include <stddef.h>
#include <stdint.h>

namespace ospi {

// DS13313 is rated for DTR up to 110 MHz without DQS and 100 MHz with it
// (Tables 77 and 78, 2.7..3.6 V, 20 pF). Higher is allowed for experiments,
// up to the SDR limit (Table 76).
constexpr uint32_t MIN_CLK_MHZ = 2;
constexpr uint32_t MAX_CLK_MHZ = 140;
constexpr uint32_t TIMEOUT_MS = 100; // per command / data phase

// One OCTOSPIM port 1 pin: port, pin, alternate function, pull
struct Pin {
  GPIO_TypeDef* port;
  uint16_t pin;
  uint8_t af;
  uint32_t pull;
};

// How the data phase uses the OCTOSPI FIFO: Hal = HAL_OSPI_Transmit /
// HAL_OSPI_Receive (one byte per access, with a timeout check per byte),
// Cpu = 32-bit accesses by the CPU, Mdma = MDMA (see transmit / receive),
// MdmaQuiet = MDMA with a quiet wait (see mdma_quiet_wait)
enum class Access : uint32_t { Hal = 0, Cpu = 1, Mdma = 2, MdmaQuiet = 3 };

// The settings. lines and the access settings are used from the next
// command / data phase on; clk_mhz, sdr, sshift, delay and delay_tap take
// effect in set_clk (which sets clk_mhz).
struct Config {
  uint32_t clk_mhz = 0;
  uint32_t lines = 1;       // data lines: 1, 4 or 8
  // SDR data (one transfer per CLK cycle) instead of DTR; the instruction
  // and address are SDR either way. DHQC is off with SDR data (it delays the
  // outputs a quarter cycle in DTR only).
  bool sdr = false;
  // SDR only (RM0468: SSHIFT must be 0 with DTR data): sample the read data
  // half a cycle later, at the falling edge after the one it is normally
  // sampled on
  bool sshift = false;
  // delay block (DLYB) on the sampling clock, or on DQS when a command uses
  // it: 0 = bypassed, n = unit delay n - 1, not calibrated (see dlyb_init)
  uint32_t delay = 0;
  uint32_t delay_tap = 1;   // its tap (phase), 1..12
  Access access = Access::Hal;
  uint32_t mdma_burst = 2;  // 0..3, see ospi_host.cpp
  uint32_t mdma_rd_req = 32; // bytes per MDMA read request: 16 or 32
  uint32_t mdma_tail = 2;   // writes whose length isn't a multiple of 4: 0..2
};
extern Config cfg;

enum class Status {
  Ok,
  BadClock,    // outside MIN_CLK_MHZ..MAX_CLK_MHZ: nothing changed
  ClockConfig, // HAL_RCCEx_PeriphCLKConfig failed (whatever came after it)
  Init,        // HAL_OSPI_Init failed
  IoManager,   // HAL_OSPIM_Config failed
};

// The pins as alternate function, very high speed, and the I/O compensation
// cell (the datasheet's OCTOSPI timings assume it). False: the compensation
// cell did not become ready within 10 ms (the pins are set up anyway).
bool init_pins(const Pin* pins, size_t n);

// (Re)start OCTOSPI1 at mhz with cfg.delay / cfg.delay_tap: a full reset of
// the OCTOSPI, its delay block and the I/O manager first (needed after failed
// reads with the delay block on).
Status set_clk(uint32_t mhz);
uint32_t kernel_hz(); // the OCTOSPI kernel clock (PLL2R)
uint32_t prescaler(); // the OCTOSPI prescaler (CLK = kernel / prescaler)

// The command phases (instruction, address, dummy cycles) of one transaction;
// with nbytes > 0 a data phase of nbytes follows with transmit or receive,
// with nbytes = 0 the transaction is complete when this returns. dqs: sample
// the read data on DQS.
bool command(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
             bool has_addr = false, uint32_t addr = 0);
// The data phase of the command just sent: nbytes bytes.
// receive also flushes bytes the OCTOSPI received beyond nbytes (ES0491
// 2.8.9, with DQS), so they can't end up in the next read.
bool transmit(const uint8_t* data);
bool receive(uint8_t* data);

// After a failed command or data phase: HAL_OSPI_Abort. Without it the HAL
// stays busy after a timeout and refuses every later transfer (error 0x10).
// True: ready for the next command. False: the OCTOSPI didn't stop (or
// set_clk() was never called); only set_clk() can help then.
bool abort();
uint32_t hal_error(); // HAL_OSPI_GetError: 1 = timeout, 2 = transfer, 0x10 = busy, 4 = DMA
uint32_t sr();        // the OCTOSPI's SR now

// Where the last transfer failed: the step, the OCTOSPI's SR at that moment
// (BUSY, FLEVEL, FTF, TCF, TEF), bytes done of the data phase, and ms since
// the step started. step is "" when nothing failed since the last command or
// clear_failure.
struct Failure {
  const char* step;
  uint32_t sr;
  uint32_t done;
  uint32_t len;
  uint32_t ms;
};
const Failure& last_failure();
void clear_failure();

// Data phase timing with the DWT cycle counter, for data phases of 32 bytes
// and more with Access::Cpu, Mdma and MdmaQuiet (no bus access, so it doesn't
// disturb the MDMA like the SR sampling may): measured = from just before the
// start (write: DMAEN set or the first DR write; read: AR/IR rewritten) until
// TC is seen (reads: TC itself, even when the MDMA is still emptying the
// FIFO); ideal = the bus cycles at clk_mhz (8 SDR instruction cycles, the
// dummy cycles on reads, the data at 2 x lines bits per cycle; not the
// address phase; SDR data: lines bits per cycle); excess = measured - ideal,
// in CPU cycles. The smallest
// excess is the fixed overhead (start latency, end detection); more than
// that = CLK stopped (FIFO empty/full) or late end detection.
// pre / post: CPU cycles before and after it in the same call (sums):
// pre = from entering ospi::transmit / receive's data phase code to the
// start (buffer copy, cache clean, MDMA setup), post = from TC seen to the
// return (MDMA stop, cache invalidate, copy out of the MDMA buffer).
struct PhaseTime {
  uint32_t count;
  int64_t sum;    // of the excess
  int32_t min, max;
  uint32_t ideal; // of the last one
  int64_t pre, post;
};
// FIFO stall indicators (Access::Cpu and Mdma; see ospi_host.cpp): data
// phases (xfers) in which the FIFO was seen empty on a write / full on a
// read, and the number of times (events).
// leftover_reads / leftover_bytes: reads after which the OCTOSPI still had
// bytes in the FIFO (or stayed busy) and was flushed with an abort (ES0491
// 2.8.9, see receive), and the bytes found (FLEVEL).
struct Stats {
  uint32_t fifo_empty_events, fifo_empty_xfers;
  uint32_t fifo_full_events, fifo_full_xfers;
  PhaseTime wr, rd;
  uint32_t leftover_reads, leftover_bytes;
};
const Stats& stats();
void reset_stats();

} // namespace ospi
