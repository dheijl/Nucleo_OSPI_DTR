// OCTOSPI controller for the Alchitry Au octal SPI DTR test (FPGA side:
// AlchitryAuTests/nucleo_ospi_dtr). The DTR (double transfer rate) version of
// Nucleo_OSPI: the data moves on both CLK edges.
//
// Loop: wait for DRQ from the Au, read 196 bytes from the Au (READ command),
// then write the "quick brown fox" text to the Au (WRITE command), and print
// what was sent and received as "TX: <hex>" / "RX: <hex>" lines on Serial (the
// ST-LINK virtual COM port, 115200 baud).
//
// Transaction format (README.md, "Transaction format"): the instruction is
// always 8 SDR cycles on IO0, and the opcode tells the Au how many lines the
// data uses. The data is DTR. Reads have 8 dummy cycles: the Au design has
// that number built in (DUMMY in alchitry_top.sv), so d<n> with another
// value shifts the read data. Writes send 1 byte more than the data (2 on 8
// lines, to keep the length even): the Au stores each data cycle at the
// falling edge after it, so it needs one more cycle after the last data.
//
// Serial commands (end with a newline):
//   f<MHz>   set CLK, e.g. "f50" (whole MHz, 2..MAX_CLK_MHZ)
//   l<n>     data bus width: l1, l4 or l8 (the instruction is always 1 line)
//   d<n>     dummy cycles before the read data, 0..31. Must equal DUMMY
//            in the Au's alchitry_top.sv (8, allowed 2..15; changing it
//            there needs a rebuild and reflash), or every READ is shifted.
//   q<n>     DQS: q0 = off, sample reads on the OCTOSPI's own clock;
//            q1 = on, sample reads on the Au's DQS (PB2)
//   y<n>     delay block on the sampling clock (or on DQS with q1):
//            y0 = bypassed, y1..y128 = unit delay n-1, not calibrated
//   k<n>     delay block tap (phase), 1..12, default 1: the delay is about
//            k x (unit delay), see dlyb_init
//   w<n>     warmup read before the first exchange after a setup: n bytes,
//            even, 0..196 (default 196; w0 = off), see need_warmup
//   e<n>     what to write: e0 = the fox text (default), e1 = echo the bytes
//            just read, so random test data also exercises the write path
//   u<n>     how the data phase uses the OCTOSPI FIFO: u0 = HAL_OSPI_Transmit
//            / HAL_OSPI_Receive, a byte at a time (default: slower than the
//            bus, so CLK stalls between data cycles), u1 = 32-bit accesses
//            (ospi_transmit / ospi_receive: CLK mostly runs continuously,
//            up to 80 MHz), u2 = MDMA (data phases of 32 bytes and more;
//            shorter ones as u1), u3 = MDMA, but the CPU doesn't poll during
//            the first 90 % of the data phase (r<n> then prints no FIFO line,
//            only the TIME line, see PhaseTime)
//   b<n>     MDMA accesses (u2/u3): b0 = single 32-bit accesses, b1 =
//            4-beat bursts on the SRAM side, b2 = also on DR (default),
//            b3 = 8-beat bursts on both sides on 32-byte read requests (x32)
//   x<n>     bytes per MDMA read request (u2/u3): x16 or x32 (default), see
//            mdma_rd_req
//   a<n>     MDMA writes whose length isn't a multiple of 4 (u2/u3): a0 =
//            chained byte step for the last 1..3 bytes, a1 = 16-bit
//            accesses for even lengths, a2 = the CPU writes the first
//            n % 4 + 16 bytes (default), see mdma_tail_mode
//   t        do one transaction now, without waiting for DRQ (scope checks)
//   ?        print the current settings
//
// Loopback test (loop_test.py in the Au project drives it):
//   r<n>     run n loopback transfers (r0 = until stopped): each writes
//            pseudo-random data to the Au with a loop write (opcode + 0x10),
//            reads it back with a loop read and compares. Any character
//            received stops the run. Prints only errors, a progress line
//            per second and a summary (see loop_run for the format).
//   n<n>     bytes per loopback transfer, even, 2..256 (default 256)
//   z<n>     seed for the loopback data (default 1); transfer i of a run
//            gets the same data for the same seed and length
//   o<n>     r<n> repeats transfer n (its data, and its seed in m1/m2)
//            on every iteration instead of transfers 0, 1, 2, ...; to
//            test one data pattern that failed; o0 = off (default)
//   v<n>     v1: after each loopback error also print the bytes read, the
//            bytes written and those of a second read (hex), v0 = off
//   m<n>     what r<n> runs: m0 = loopback (above, default), m1 = PRBS
//            read only, m2 = PRBS write only (see "PRBS tests" below),
//            m3 = loopback with the PRBS data of m1/m2 (the same bytes per
//            transfer, but loop opcodes: no address phase)
//   c<n>     calibrate the delay block: for y1..y128 at the current k, n
//            PRBS reads (default 1000), then set y to the middle of the
//            longest run of error-free y values (see calibrate)
//   cp<n>    the same with crafted data instead of PRBS reads: 12 buffers
//            (crosstalk, isolated pulses, PRBS7 per line, switching, long
//            runs), stored with loop writes, n reads per y (default 1000);
//            also counts bad reads per IO line (see pattern_fill)
//   g<L>     cp<n> reads the real bytes +-L around the IO1 crosstalk
//            failure (seed 1 transfer 4366010 byte 171) in random
//            surroundings instead; g0 = off (default; see context_fill).
//            g<before>:<after>[:<k>[:<hex>]]: an uneven context, byte
//            171+k (signed) inverted, or only the lines in the hex mask
//   h<seed>:<i>   harvesting: add transfer i of seed <seed> (its loopback
//            data, as r<n> in m0) to the harvested list, quietly;
//            hp<seed>:<i> the same with its PRBS data (m1, m2, m3); hc clears
//            the list, h or h? prints its size. Up to HARV_MAX transfers.
//            loop_test.py --save collects transfers that failed in a run,
//            --hcalibrate uploads them (see "Harvesting" below).
//   ch<n>    calibrate the delay block like cp<n>, with the harvested
//            transfers as the buffers: n reads of each per y (default 100),
//            n<n> bytes each (the length they were harvested with)
//   i<n>[:<hex>]  set the Au's input delay (IDELAY taps on its IO inputs,
//            0..31, 78 ps each; where it samples writes and instructions)
//            for all lines, or for the lines in the hex mask (bit n = IOn),
//            e.g. i12 or i3:81; then print the taps the Au reports. A
//            larger tap makes the Au sample earlier in each transfer.
//   j<n>     the same for the Au's CLK input (0..31): samples later (and
//            the Au's read data goes out later)
//   cw<n>    calibrate the Au's write sampling per IO line: for skew s =
//            data tap - CLK tap = -31..31 (all lines together), n PRBS
//            writes (default 1000) with a status read after each, counting
//            bad writes per line; then each line's data tap and the CLK tap
//            put every line in the middle of its own clean run (see
//            calibrate_write). Needs working reads (the results come back
//            in status reads): c<n> first.
//   cwh<n>   the same with the harvested transfers (hp<seed>:<i>, PRBS
//            only) instead of new seeds: n writes of each per s (default
//            100). Harvest them with m2 runs (r<n>) at taps just outside
//            each line's window; loop_test.py --wauto does it all.
//
// PRBS tests (Au opcodes 0xA_/0xB_/0xC_ + lines, see the Au's README): the
// seed of each transfer goes to the Au in a 32-bit SDR address phase on
// IO0, and both sides generate the same data from it (prbs_fill), so a
// transfer goes in one direction only:
//   m1  PRBS read: the Au sends, the Nucleo compares. Errors are READ, or
//       SEED if the Au's status shows it got another seed.
//   m2  PRBS write: the Nucleo sends, the Au compares; the Nucleo then
//       reads the Au's status. Errors are WRITE, SEED (the Au got another
//       seed: address phase or opcode), or STATUS (no two status reads
//       agreed, so the result is unknown).
//
// There is no sample shift (s<n> in Nucleo_OSPI): RM0468 requires SSHIFT = 0
// with DTR data; the OCTOSPI then samples half a cycle after the edge the Au
// sends on. The Au's clock-to-out time plus the wires (~8-10 ns) is longer
// than that above ~50 MHz, so without DQS the delay block (y, k) must make up
// the difference. With DQS (q1) the Au sends a strobe with the data and the
// delay block centres it (about a quarter period, RM0468).
//
// DHQC is always on (DS13313: needed for the DTR rates): the OCTOSPI changes
// its outputs a quarter cycle after each edge. It needs a prescaler of at
// least 2 (register value 1), which this uses.
//
// CLK: OCTOSPI1's kernel clock comes from PLL2R at 2 x CLK, and the OCTOSPI
// prescaler divides it by 2, so any whole MHz is possible (the same trick as
// PLL3 for SPI1 in Nucleo_SPI). PLL2 also feeds SDMMC, which is not used here.
//
// IO2 is on PF7 (CN9-26), not PE2: on PE2 (CN9-14) IO2 alone read the
// previous bit at 100 MHz in Nucleo_OSPI, and PE2 also runs to CN10-25 and
// CN11-46 (Nucleo_OSPI README.md, "IO2: PF7, not PE2").

#include <Arduino.h>
#include "stm32h7xx_ll_delayblock.h"

#define DEBUG

//
// AU IS WIRED TO OCTOSPIM PORT 1, mostly on Zio connector CN10 (README.md)
//
//    NCS  PG6   CN10-13  AF10
//    CLK  PF10  CN9-11   AF9   (A5; not PB2, which is DQS)
//    IO0  PD11  CN10-23  AF9
//    IO1  PD12  CN10-21  AF9
//    IO2  PF7   CN9-26   AF10  (or CN11-11; was PE2 / CN9-14, see README.md)
//    IO3  PD13  CN10-19  AF9
//    IO4  PE7   CN10-20  AF10
//    IO5  PE8   CN10-18  AF10
//    IO6  PE9   CN10-4   AF10
//    IO7  PE10  CN10-24  AF10
//    DQS  PB2   CN10-15  AF10  (only needed for q1; pull-down)
//    DRQ  PE14  CN10-8   GPIO input
//    GND        CN10-5, 17, 22, 27
//
// In 1-line mode IO0 is the controller's output (like MOSI) and IO1 its
// input (like MISO). In 4-line mode only IO0..IO3 are used.
//
constexpr uint32_t PIN_AU_DRQ = PE14;

struct OspiPin {
  GPIO_TypeDef* port;
  uint16_t pin;
  uint8_t af;
  uint32_t pull;
};

// Weak pull-ups on NCS and the data lines keep them defined while nobody
// drives them (bus turnaround, Au not connected), as the core's pin map does.
static const OspiPin ospi_pins[] = {
  { GPIOG, GPIO_PIN_6, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // NCS
  { GPIOF, GPIO_PIN_10, GPIO_AF9_OCTOSPIM_P1, GPIO_NOPULL }, // CLK
  { GPIOD, GPIO_PIN_11, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO0
  { GPIOD, GPIO_PIN_12, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO1
  { GPIOF, GPIO_PIN_7, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO2 (PF7; PE2 was late at 100 MHz)
  { GPIOD, GPIO_PIN_13, GPIO_AF9_OCTOSPIM_P1, GPIO_PULLUP }, // IO3
  { GPIOE, GPIO_PIN_7, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO4
  { GPIOE, GPIO_PIN_8, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO5
  { GPIOE, GPIO_PIN_9, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO6
  { GPIOE, GPIO_PIN_10, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLUP }, // IO7
  // DQS: low while the Au doesn't drive it (it does only during read data)
  { GPIOB, GPIO_PIN_2, GPIO_AF10_OCTOSPIM_P1, GPIO_PULLDOWN }, // DQS
};

// Bring-up starts slow (README.md, "Bring-up order").
constexpr uint32_t START_CLK_MHZ = 10;
// DS13313 is rated for DTR up to 110 MHz without DQS and 100 MHz with it
// (Tables 77 and 78, 2.7..3.6 V, 20 pF). Higher is allowed for experiments,
// up to the SDR limit (Table 76).
constexpr uint32_t MAX_CLK_MHZ = 140;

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
constexpr uint32_t START_LINES = 1;
constexpr uint32_t START_DUMMY = 8; // = DUMMY in the Au's alchitry_top.sv

constexpr uint32_t OSPI_TIMEOUT_MS = 100;

static OSPI_HandleTypeDef hospi;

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
static OspiFail ospi_fail = { "", 0, 0, 0, 0 };

static void note_fail(const char* step, uint32_t done, uint32_t len, uint32_t t0)
{
  ospi_fail.ms = millis() - t0;
  ospi_fail.sr = hospi.Instance->SR;
  ospi_fail.step = step;
  ospi_fail.done = done;
  ospi_fail.len = len;
}

static uint32_t clk_mhz = 0;
static uint32_t lines = START_LINES;
static uint32_t dummy = START_DUMMY;
static bool use_dqs = false;      // q<n>
// Delay block (DLYB) on the sampling clock, or on DQS with q1. 0 = bypassed.
static uint32_t dly_setting = 0; // y<n>: 0 = bypassed, else unit delay n-1
static uint32_t dly_tap = 1;     // k<n>: tap (phase) 1..12

static uint8_t write_op()
{
  return lines == 8 ? 0x8E : lines == 4 ? 0x3E : 0x0E;
}
static uint8_t read_op()
{
  return lines == 8 ? 0x8D : lines == 4 ? 0x6D : 0x0D;
}
// extra bytes at the end of a write (the Au needs one more CLK cycle)
static uint32_t write_pad()
{
  return lines == 8 ? 2 : 1;
}

const char* tqbf =
"the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n\
the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n";

// 256 bytes + the write padding (2 bytes on 8 lines)
static uint8_t txbuf[260];
static uint8_t rxbuf[260];
static uint8_t rxbuf2[260]; // loopback: second read after an error

// loopback test settings (n, z, v, m)
static uint32_t loop_len = 256;
static uint32_t loop_seed = 1;
static uint32_t loop_only = 0; // o<n>: repeat transfer n, 0 = off
static bool pat_ctx = false;     // g...: cp<n> reads real context instead of the 12 buffers
static uint32_t ctx_before = 0;  //   real bytes before byte 171
static uint32_t ctx_after = 0;   //   and after it
static bool ctx_ko = false;      //   one context byte inverted:
static int32_t ctx_ko_at = 0;    //   at 171 + this
static uint8_t ctx_ko_mask = 0xFF; //  these bits of it (XOR)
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
static Harvested harv[HARV_MAX];
static uint32_t harv_count = 0;
static bool loop_dump = false;
enum LoopMode : uint32_t { MODE_LOOP = 0, MODE_PRBS_READ = 1, MODE_PRBS_WRITE = 2, MODE_LOOP_PRBS = 3 };
static uint32_t loop_mode = MODE_LOOP;
static const char* const mode_names[] = { "loop", "PRBS read", "PRBS write", "loop with PRBS data" };

// The first transfer after a setup (f, l, d, q, k, y, w) has different read
// latency with the delay block on (seen from 75 MHz up, and at 10 MHz with
// DQS), so its READ data is shifted; waiting longer doesn't help, only a transfer
// does. transaction() does one throwaway read first when this is set.
// A 2-byte warmup was enough at 100 and 110 MHz, but not at 10 MHz with DQS
// (q1 k1 y64: line 0 failed with w0 and w2, passed with w196). A full-length
// read costs nothing that matters, once per setup.
static bool need_warmup = true;
static uint32_t warmup_bytes = 196; // w<n>
// e<n>: write back what was read instead of the fox text
static bool echo_mode = false;
// u<n>: how the data phase uses the OCTOSPI FIFO: u0 = HAL_OSPI_Transmit /
// HAL_OSPI_Receive (one byte per access, with a timeout check per byte),
// u1 = 32-bit accesses by the CPU, u2 = MDMA (see ospi_transmit /
// ospi_receive), u3 = MDMA with a quiet wait (see mdma_quiet_wait)
enum FillMode : uint32_t { FILL_HAL = 0, FILL_CPU = 1, FILL_MDMA = 2, FILL_MDMA_QUIET = 3 };
static uint32_t fill_mode = FILL_HAL;
static const char* const fill_names[] = { "HAL", "32-bit", "MDMA", "MDMA, quiet wait" };
// u2: data phases shorter than this use the u1 code: they fit in the
// 32-byte FIFO (a read cannot stall CLK, a write is over before a stall
// matters), so setting up the MDMA would only cost time
static constexpr uint32_t MDMA_MIN_LEN = 32;
// u2 moves the data through this buffer (cache maintenance on whole 32-byte
// lines of a buffer of its own: the caller's buffer may share cache lines
// with other variables, which an invalidate would destroy). Longer data
// phases fall back to u1.
static constexpr uint32_t MDMA_BUF_LEN = 4096;
alignas(32) static uint8_t mdma_buf[MDMA_BUF_LEN];
static MDMA_Channel_TypeDef* const MDMA_CH = MDMA_Channel0;
// b<n>: MDMA accesses per 16-byte request: b0 = 4 single 32-bit accesses
// on both sides, b1 = one 4-beat burst on the SRAM side, b2 = 4-beat
// bursts on both sides, also on the fixed DR address (default). Measured
// 2026-12-09 (DWT timing, 90 MHz, 254 bytes): b0 stalls CLK on writes and
// falls behind on reads (the DR accesses are the slow part; b1 doesn't
// help), b2 cuts ~450 ns per data phase and keeps up at 90 MHz; data
// correct with the fixed-address bursts.
// b3 = 8-beat bursts on both sides where the request moves 32 bytes (reads
// with x32), elsewhere as b2.
static uint32_t mdma_burst = 2;
static const char* const burst_names[] = { "single", "burst SRAM", "burst SRAM+DR", "burst 8 SRAM+DR" };
// x<n>: bytes the MDMA moves per read request (TLEN + 1): x16 = the FIFO
// threshold, x32 (default) = two thresholds' worth per request, halving the
// per-request overhead that stalled CLK on x16 reads above 75 MHz (~1 CLK
// cycle per request). Measured 2026-12-09 (u3 b2, 254 minus 62 bytes read
// excess): x16 +160 / +177 ns at 80 / 90 MHz, x32 0 / -34 ns, so reads keep
// CLK running at 90 MHz; b3 (one 8-beat burst) +16 / +4, so b2 stays. The request
// still comes at FTF (16 bytes present): when the MDMA reads DR before the
// other 16 have arrived, the OCTOSPI holds the bus access until they have
// (RM0468 OCTOSPI_DR: "the read operation is stalled until enough data is
// present or until the transfer is complete"), so the data stays correct.
// Writes keep 16 (their FTF only promises 16 free bytes; they don't stall CLK
// up to 90 MHz anyway).
static uint32_t mdma_rd_req = 32;
// a<n>: how an MDMA write (u2/u3) handles a length that isn't a multiple of
// 4 (the 258-byte loop writes: 256 + 2 bytes padding on l8):
// a0 = 32-bit accesses for n & ~3 bytes, then a chained second MDMA step
// (mdma_tail_node) writes the last 1..3 bytes one at a time. At 90 MHz the
// FIFO ran empty before those in ~30 % of the writes: during the block the
// FIFO level hovers just above the threshold (each request refills just in
// time), so there is no slack left for loading the linked list item and a
// new request.
// a1 (default) = for even lengths the whole write in one block of 16-bit
// accesses (8-beat bursts = the same 16 bytes per request), no second step;
// odd lengths (l1/l4 padding) as a0. Multiples of 4 always use 32-bit.
// Measured 2026-12-09 (90 MHz, 258 bytes): write empty 35.6 % -> 0.006 %,
// but write excess avg 456 -> 750 ns (+67 / +109 / +294 ns at 75/80/90
// MHz): 16-bit bursts to DR are slower than the bus, CLK pauses all
// through the write and the counter misses it. Not usable.
// a2 = the CPU writes the first n % 4 + 16 bytes (MDMA_HEAD_BYTES) into
// the empty FIFO before DMAEN (that starts the transfer), the MDMA the rest
// in 32-bit bursts, ending with the last byte: no second step, no 16-bit
// accesses. The head plus the 8 instruction cycles give the MDMA's first
// request ~190 ns at 90 MHz. The padding stays at the end (the Au needs it
// there). Measured 2026-12-09 (100,000 loop transfers, 258-byte writes,
// 0 bad): write excess avg a2 320 / 301 / 320 ns at 75 / 80 / 90 MHz,
// flat over the rates (no stall), a0 287 / 389 / 367 (and 378-501 in
// other runs, depending on how often the tail stalls). Default a2.
static uint32_t mdma_tail_mode = 2;
static const char* const tail_names[] = { "chained", "16-bit", "CPU head" };
static constexpr uint32_t MDMA_HEAD_BYTES = 16; // a2: bytes the CPU writes after the n % 4
// FIFO threshold in bytes (HAL value; the register field FTHRES is one less):
// FTF = at least this many bytes free (write) / present (read); the u1 loops
// move this many bytes per SR check. Must be a multiple of 4, at most 32.
static constexpr uint32_t FIFO_THRESHOLD = 16;
// u1 stall indicators, from the SR value the loops read anyway (r<n> resets
// and prints them): FLEVEL 0 seen while a write still has bytes to queue
// (FIFO empty: CLK stops, or is about to), FLEVEL 32 seen during a read
// (FIFO full: CLK stopped). Sampled once per 16-byte chunk, so a short
// empty/full between two polls can be missed. u2 samples SR continuously
// while the MDMA works and counts each change into empty/full as one event,
// so its event counts are closer to the real number of stalls.
static uint32_t fifo_empty_events, fifo_empty_xfers;
static uint32_t fifo_full_events, fifo_full_xfers;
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
static PhaseTime time_wr, time_rd;
static void time_reset()
{
  time_wr = time_rd = { 0, 0, INT32_MAX, INT32_MIN, 0 };
}

static void init_pins();
static bool set_clk(uint32_t mhz, bool quiet = false);
static bool ospi_init();
static bool dlyb_init();
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
                     bool has_addr = false, uint32_t addr = 0);
static void transaction();
static void print_settings();
static bool wait_sdata();
static bool poll_commands();
static void loop_run(uint32_t count);
enum CalSource { CAL_PRBS, CAL_PATTERN, CAL_HARVEST }; // c, cp, ch
static void calibrate(uint32_t per_y, CalSource src);
static void calibrate_write(uint32_t per_s, bool harvested);
static void set_input_delay(const char* arg, bool clk);
static bool prbs_selftest();
static void print_hex(uint8_t x);
static void print_hex32(uint32_t x);

// Data phase of a write command (after ospi_cmd): sends the command's
// length (DLR + 1) bytes from data.
// An indirect write with an address starts with the first write to DR, and
// when the FIFO runs empty the OCTOSPI stops CLK until the software writes
// more (RM0468 25.4.8 / 25.4.13). HAL_OSPI_Transmit writes one byte at a
// time, slower than the bus sends them, so CLK stalls during the data phase.
// u1 waits for FTF (at least FIFO_THRESHOLD = 16 bytes free), then writes
// 16 bytes as four 32-bit words without reading SR in between (one slow
// peripheral read per 16 bytes instead of per 4); the last chunk may be
// shorter, its last 0..3 bytes go one at a time. Otherwise the same
// sequence as the HAL (FMODE indirect write, wait for TC, clear it, state
// READY).
// u2 lets the MDMA fill the FIFO (ospi_transmit_mdma), for data phases of
// MDMA_MIN_LEN..MDMA_BUF_LEN bytes; others use the u1 code.
static bool ospi_transmit_cpu(const uint8_t* data);
static bool ospi_transmit_mdma(const uint8_t* data, uint32_t n);
static bool ospi_transmit(const uint8_t* data)
{
  if (fill_mode == FILL_HAL) {
    uint32_t t0 = millis();
    if (HAL_OSPI_Transmit(&hospi, const_cast<uint8_t*>(data), OSPI_TIMEOUT_MS) != HAL_OK) {
      note_fail("write (HAL_OSPI_Transmit)", 0, hospi.Instance->DLR + 1, t0);
      return false;
    }
    return true;
  }
  uint32_t n = hospi.Instance->DLR + 1;
  if (fill_mode >= FILL_MDMA && n >= MDMA_MIN_LEN && n <= MDMA_BUF_LEN) {
    return ospi_transmit_mdma(data, n);
  }
  return ospi_transmit_cpu(data);
}

static uint32_t phase_ideal(uint32_t n, bool write);
static void phase_record(PhaseTime& t, uint32_t start, uint32_t end, uint32_t ideal);

// u1 also records the TIME: data phase timing (PhaseTime), for data phases
// of MDMA_MIN_LEN bytes and more, as u2/u3 do, so the three can be compared
// (start just before the first DR write / the AR or IR write, end at TCF)
static bool ospi_transmit_cpu(const uint8_t* data)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("write: state not CMD_CFG", 0, 0, millis());
    return false;
  }
  OCTOSPI_TypeDef* o = hospi.Instance;
  uint32_t n = o->DLR + 1;
  const uint32_t ideal = phase_ideal(n, true);
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, 0U); // FMODE 00 = indirect write
  uint32_t t0 = millis();
  uint32_t k = 0;
  bool empty_seen = false;
  const uint32_t start = DWT->CYCCNT;
  while (k < n) {
    uint32_t sr = o->SR;
    if (!(sr & OCTOSPI_SR_FTF)) {
      if (millis() - t0 > OSPI_TIMEOUT_MS) {
        note_fail("write: FIFO wait", k, n, t0);
        hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
        return false;
      }
      continue;
    }
    if (k > 0 && (sr & OCTOSPI_SR_FLEVEL) == 0) { // k 0: not started yet
      fifo_empty_events++;
      empty_seen = true;
    }
    // FTF: at least FIFO_THRESHOLD bytes free, so a whole chunk (or the
    // shorter rest) fits without looking at SR again
    uint32_t end = k + (n - k < FIFO_THRESHOLD ? n - k : FIFO_THRESHOLD);
    while (end - k >= 4) {
      uint32_t w;
      memcpy(&w, data + k, 4); // little-endian: byte k goes out first
      *(__IO uint32_t*)&o->DR = w;
      k += 4;
    }
    while (k < end) {
      *(__IO uint8_t*)&o->DR = data[k++];
    }
  }
  fifo_empty_xfers += empty_seen;
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (millis() - t0 > OSPI_TIMEOUT_MS) {
      note_fail("write: TC wait", k, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      return false;
    }
  }
  if (n >= MDMA_MIN_LEN) {
    phase_record(time_wr, start, DWT->CYCCNT, ideal);
  }
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  return true;
}

// Data phase of a read command (after ospi_cmd): receives the command's
// length (DLR + 1) bytes into data. As for writes: when the FIFO is full
// the OCTOSPI stops CLK until the software reads, and HAL_OSPI_Receive
// reads one byte at a time, so after the first 32 bytes (the FIFO) CLK
// stalls during the data phase. u1 waits for FTF (at least FIFO_THRESHOLD
// = 16 bytes in the FIFO) and reads them as four 32-bit words; the last
// 0..15 bytes are read after TCF (all received, and fewer than 32 bytes
// cannot fill the FIFO), words first, then 0..3 single bytes. Otherwise the
// same sequence as the HAL (FMODE indirect read, start by rewriting AR or
// IR, wait for TC, clear it, state READY).
// u2 lets the MDMA empty the FIFO (ospi_receive_mdma), for data phases of
// MDMA_MIN_LEN..MDMA_BUF_LEN bytes; others use the u1 code.
static bool ospi_receive_cpu(uint8_t* data);
static bool ospi_receive_mdma(uint8_t* data, uint32_t n);
static bool ospi_receive(uint8_t* data)
{
  if (fill_mode == FILL_HAL) {
    uint32_t t0 = millis();
    if (HAL_OSPI_Receive(&hospi, data, OSPI_TIMEOUT_MS) != HAL_OK) {
      note_fail("read (HAL_OSPI_Receive)", 0, hospi.Instance->DLR + 1, t0);
      return false;
    }
    return true;
  }
  uint32_t n = hospi.Instance->DLR + 1;
  if (fill_mode >= FILL_MDMA && n >= MDMA_MIN_LEN && n <= MDMA_BUF_LEN) {
    return ospi_receive_mdma(data, n);
  }
  return ospi_receive_cpu(data);
}

static bool ospi_receive_cpu(uint8_t* data)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("read: state not CMD_CFG", 0, 0, millis());
    return false;
  }
  OCTOSPI_TypeDef* o = hospi.Instance;
  uint32_t n = o->DLR + 1;
  uint32_t ar = o->AR, ir = o->IR;
  const uint32_t ideal = phase_ideal(n, false);
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, OCTOSPI_CR_FMODE_0); // 01 = indirect read
  const uint32_t start = DWT->CYCCNT;
  if (o->CCR & OCTOSPI_CCR_ADMODE) {
    o->AR = ar; // starts the transfer
  }
  else {
    o->IR = ir;
  }
  uint32_t t0 = millis();
  uint32_t k = 0;
  bool full_seen = false;
  uint32_t t_tc = 0; // DWT time when TCF was first seen
  bool tc_seen = false;
  while (k < n) {
    uint32_t sr = o->SR;
    if (!tc_seen && (sr & OCTOSPI_SR_TCF)) {
      t_tc = DWT->CYCCNT;
      tc_seen = true;
    }
    uint32_t left = n - k, chunk;
    if (left >= FIFO_THRESHOLD && (sr & OCTOSPI_SR_FTF)) {
      chunk = FIFO_THRESHOLD; // FTF: at least FIFO_THRESHOLD bytes in the FIFO
      if ((sr & OCTOSPI_SR_FLEVEL) >> OCTOSPI_SR_FLEVEL_Pos >= 32) {
        fifo_full_events++;
        full_seen = true;
      }
    }
    else if (left < FIFO_THRESHOLD && (sr & OCTOSPI_SR_TCF)) {
      chunk = left; // all received, the rest is in the FIFO (< 16 bytes: no stall)
    }
    else {
      if (millis() - t0 > OSPI_TIMEOUT_MS) {
        note_fail("read: FIFO wait", k, n, t0);
        hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
        return false;
      }
      continue;
    }
    uint32_t end = k + chunk;
    while (end - k >= 4) {
      uint32_t w = *(__IO uint32_t*)&o->DR;
      memcpy(data + k, &w, 4); // little-endian: the first byte received is byte k
      k += 4;
    }
    while (k < end) {
      data[k++] = *(__IO uint8_t*)&o->DR;
    }
  }
  fifo_full_xfers += full_seen;
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (millis() - t0 > OSPI_TIMEOUT_MS) {
      note_fail("read: TC wait", k, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      return false;
    }
  }
  if (n >= MDMA_MIN_LEN) {
    phase_record(time_rd, start, tc_seen ? t_tc : DWT->CYCCNT, ideal);
  }
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  return true;
}

// ------------------------------------------------------------- u2: MDMA
// The MDMA moves the data between mdma_buf and DR on the OCTOSPI's FIFO
// threshold request (MDMA_REQUEST_OCTOSPI1_FIFO_TH): each request starts
// one buffer transfer of FIFO_THRESHOLD bytes (reads: mdma_rd_req, x<n>),
// in 32-bit single accesses or bursts (b<n>),
// the same chunk the u1 loops move per FTF (FTF: at least that many bytes
// free on a write, present on a read; at the end of a read also set for
// fewer, so the last chunk may be shorter). The registers are set directly
// (no HAL MDMA handle, no interrupts); the CPU polls for the end and
// samples SR meanwhile for the stall counters.
// Why not HAL_OSPI_Transmit_DMA / HAL_OSPI_Receive_DMA:
// - They are interrupt driven (HAL_MDMA_Start_IT, the end comes from the
//   OCTOSPI's TC interrupt): they need an MDMA_HandleTypeDef linked to
//   hospi.hmdma, OCTOSPI1_IRQHandler and MDMA_IRQHandler calling the HAL
//   handlers (STM32duino has neither), and completion callbacks. The rest of
//   this firmware is polled and sequential, and the interrupt entry/exit
//   per transfer adds latency for nothing.
// - The MDMA block is the whole length (DLR + 1). With 32-bit accesses
//   that must be a multiple of 4, so e.g. the 2-byte write padding would
//   force byte accesses: 4 times as many slow DR accesses, which is the
//   bottleneck being removed. Here the MDMA moves n & ~3 and the CPU the rest.
// - Polling lets the CPU watch FLEVEL during the transfer (stall counters),
//   which is the point of the measurement.
// - Same style as u1, which also bypasses HAL_OSPI_Transmit/Receive for speed.
// 32-bit accesses only move multiples of 4 bytes: the MDMA moves the first
// m = n & ~3. A write's last 0..3 bytes go in a second, chained MDMA step
// (mdma_tail_node, single byte writes): when the CPU wrote them after
// seeing the MDMA done, the FIFO had already run empty at 75 MHz and up
// (one CLK stall before the last cycle of every 258-byte write, ~250-300
// ns). That is a0; a1 and a2 (default) avoid the second step
// (mdma_tail_mode). A read's last 0..3 bytes are read by the CPU after TC: the bus is
// done by then, so that can't stall CLK.
// STM32duino turns the D-cache on and mdma_buf is in cacheable AXI SRAM:
// clean it before a write, invalidate it after a read (whole lines; it is
// 32-byte aligned and nothing else lives in its lines).

// The chained second step of a write (see above): a linked list item,
// which the MDMA loads from memory when the first block is done; CTCIF is
// only set after it. Same layout as the channel registers CTCR..CMDR (as
// HAL's MDMA_LinkNodeTypeDef), at least 8-byte aligned; here 32, padded to
// two whole cache lines, so cleaning it can't touch other variables.
struct alignas(32) MdmaNode {
  uint32_t ctcr, cbndtr, csar, cdar, cbrur, clar, ctbr, reserved, cmar, cmdr;
  uint32_t pad[6];
};
static MdmaNode mdma_tail_node;

// Enables the channel set up by mdma_start(..., enable false). From then on
// it acts on the OCTOSPI's FIFO threshold request, even while DMAEN is still
// 0 (seen with a2, 2026-12-09: with the channel enabled before the CPU's
// head writes, the MDMA's first 16 bytes landed between them, as soon as
// the FIFO had 16 bytes free, before DMAEN was set).
static void mdma_enable()
{
  MDMA_CH->CCR |= MDMA_CCR_EN;
}

// enable false: set up only, mdma_enable starts it.
// clar: address of the next linked list item, 0 = none; req: bytes per
// request (buffer transfer, TLEN + 1), 16 or 32; size: access size, 2 = 32
// bits, 1 = 16 bits (a1 writes, see mdma_tail_mode); len must be a multiple
// of it
static void mdma_start(uint32_t src, uint32_t dst, uint32_t len, bool to_dr, uint32_t clar = 0,
                       uint32_t req = FIFO_THRESHOLD, uint32_t size = 2, bool enable = true)
{
  MDMA_Channel_TypeDef* ch = MDMA_CH;
  ch->CCR = 0; // EN off: the other registers are only writable then
  ch->CIFCR = MDMA_CIFCR_CTEIF | MDMA_CIFCR_CCTCIF | MDMA_CIFCR_CBRTIF
    | MDMA_CIFCR_CBTIF | MDMA_CIFCR_CLTCIF;
  const uint32_t WORD = size; // SSIZE, DSIZE, SINCOS, DINCOS: 10 = 32 bits, 01 = 16
  constexpr uint32_t INC = 2;  // SINC, DINC: 10 = increment (00 = fixed: DR)
  // TRGM 00: one buffer transfer (TLEN + 1 bytes) per request; SWRM 0:
  // hardware request; SBURST/DBURST: single accesses or 4-beat bursts
  // (b<n>, see mdma_burst)
  // BWM: bufferable writes, the MDMA doesn't wait for each write's response
  // before the next. Also for the writes to DR (as the CPU's writes in u1),
  // though there it made no difference: 90 MHz writes ran the FIFO empty in
  // 93 % of the transfers (254 bytes) with and without it (2026-12-09).
  uint32_t ctcr = (WORD << MDMA_CTCR_SSIZE_Pos) | (WORD << MDMA_CTCR_DSIZE_Pos)
    | ((req - 1) << MDMA_CTCR_TLEN_Pos) | MDMA_CTCR_BWM;
  // SBURST/DBURST: N = 2^N beats; a burst moves 16 bytes (b3 on 32-byte
  // requests: 32), so 32-bit accesses: 010 = 4 beats (011 = 8), 16-bit:
  // 011 = 8 beats. The burst must not be larger than TLEN + 1 (RM0468
  // MDMA_CxTCR), on the fixed DR address at most 16 beats. The last buffer
  // transfer of a block may be shorter (e.g. 252 = 15 x 16 + 12): the MDMA
  // handles that (b2 at 254 bytes ran clean).
  const uint32_t burst_bytes = mdma_burst >= 3 && req >= 32 ? 32 : 16;
  const uint32_t burst = __builtin_ctz(burst_bytes >> size);
  const uint32_t mem_burst = mdma_burst >= 1 ? burst : 0;
  const uint32_t dr_burst = mdma_burst >= 2 ? burst : 0;
  if (to_dr) {
    ctcr |= (INC << MDMA_CTCR_SINC_Pos) | (WORD << MDMA_CTCR_SINCOS_Pos)
      | (mem_burst << MDMA_CTCR_SBURST_Pos) | (dr_burst << MDMA_CTCR_DBURST_Pos);
  }
  else {
    ctcr |= (INC << MDMA_CTCR_DINC_Pos) | (WORD << MDMA_CTCR_DINCOS_Pos)
      | (dr_burst << MDMA_CTCR_SBURST_Pos) | (mem_burst << MDMA_CTCR_DBURST_Pos);
  }
  ch->CTCR = ctcr;
  ch->CBNDTR = len; // block = the whole transfer, no repeats
  ch->CSAR = src;
  ch->CDAR = dst;
  ch->CBRUR = 0;
  ch->CLAR = clar;
  ch->CMAR = 0;
  ch->CMDR = 0;
  // SBUS/DBUS 0 = AXI: DR (AHB3, via the AXI bus matrix) and AXI SRAM;
  // only the TCMs need 1
  ch->CTBR = MDMA_REQUEST_OCTOSPI1_FIFO_TH << MDMA_CTBR_TSEL_Pos;
  ch->CCR = 3U << MDMA_CCR_PL_Pos; // priority very high
  if (enable) {
    mdma_enable();
  }
}

// Stops the channel (if still running) and the OCTOSPI's DMA requests.
// Every u2 exit goes through here: with DMAEN left set, HAL_OSPI_Abort
// would call HAL_MDMA_Abort on hospi.hmdma, which this code doesn't use.
static void mdma_stop()
{
  MDMA_CH->CCR &= ~MDMA_CCR_EN;
  uint32_t t0 = millis();
  while ((MDMA_CH->CCR & MDMA_CCR_EN) && millis() - t0 < 2) {
  }
  CLEAR_BIT(hospi.Instance->CR, OCTOSPI_CR_DMAEN);
}

// Waits until the MDMA has moved its len bytes. Meanwhile counts FIFO
// stalls from SR: on a write FLEVEL 0 after the MDMA started and before
// its counter reaches 0, on a read FLEVEL 32; every change into that state is one event.
// *stalled tells whether the FIFO was in it at the last poll. u3 (sample
// false) doesn't read SR for that: only the MDMA's own registers.
// t_tc (reads): set to the DWT time when TCF is first seen (the last byte
// is off the bus), *tc_seen then true; read from SR in u2 and u3 (in u3
// only after the quiet wait).
static bool mdma_wait(bool write, uint32_t len, uint32_t t0, bool* stalled, bool* seen, bool sample,
                      uint32_t* t_tc = nullptr, bool* tc_seen = nullptr)
{
  OCTOSPI_TypeDef* o = hospi.Instance;
  for (;;) {
    uint32_t isr = MDMA_CH->CISR;
    uint32_t moved = len - (MDMA_CH->CBNDTR & MDMA_CBNDTR_BNDT);
    if (isr & MDMA_CISR_TEIF) {
      note_fail(write ? "write: MDMA transfer error" : "read: MDMA transfer error", moved, len, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_DMA;
      return false;
    }
    if (isr & MDMA_CISR_CTCIF) {
      return true;
    }
    if (millis() - t0 > OSPI_TIMEOUT_MS) {
      note_fail(write ? "write: MDMA wait" : "read: MDMA wait", moved, len, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      return false;
    }
    const bool want_tc = t_tc && !*tc_seen;
    if (!sample && !want_tc) {
      continue;
    }
    uint32_t sr = o->SR;
    if (want_tc && (sr & OCTOSPI_SR_TCF)) {
      *t_tc = DWT->CYCCNT;
      *tc_seen = true;
    }
    if (!sample) {
      continue;
    }
    uint32_t level = (sr & OCTOSPI_SR_FLEVEL) >> OCTOSPI_SR_FLEVEL_Pos;
    // write: moved < len, because once the MDMA has written its last word
    // the FIFO draining to 0 is the normal end, not a stall (CTCIF can come
    // later: with that case counted, 80 MHz showed 1 event in every write)
    bool now = write ? (level == 0 && moved > 0 && moved < len) : level >= 32;
    if (now && !*stalled) {
      (write ? fifo_empty_events : fifo_full_events)++;
      *seen = true;
    }
    *stalled = now;
  }
}

// Ideal data phase length in CPU cycles (see PhaseTime).
static uint32_t phase_ideal(uint32_t n, bool write)
{
  uint32_t clk_cycles = 8 + (write ? 0 : dummy) + n * 4 / lines;
  return (uint32_t)((uint64_t)clk_cycles * SystemCoreClock / (clk_mhz * 1000000ULL));
}

// end: DWT time when TCF was seen (the bus is done)
static void phase_record(PhaseTime& t, uint32_t start, uint32_t end, uint32_t ideal)
{
  int32_t ex = (int32_t)(end - start) - (int32_t)ideal;
  t.count++;
  t.sum += ex;
  t.min = ex < t.min ? ex : t.min;
  t.max = ex > t.max ? ex : t.max;
  t.ideal = ideal;
}

// u3: before polling anything, spin on the DWT cycle counter (inside the
// core, no bus access) for 90 % of the ideal data phase, so the polling
// can't get in the MDMA's way during that time.
static void mdma_quiet_wait(uint32_t start, uint32_t ideal)
{
  if (fill_mode != FILL_MDMA_QUIET) {
    return;
  }
  uint32_t quiet = ideal / 10 * 9;
  while (DWT->CYCCNT - start < quiet) {
  }
}

static bool ospi_transmit_mdma(const uint8_t* data, uint32_t n)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("write: state not CMD_CFG", 0, 0, millis());
    return false;
  }
  OCTOSPI_TypeDef* o = hospi.Instance;
  const uint32_t r = n & 3U;
  // a1: an even length that isn't a multiple of 4 goes in 16-bit accesses,
  // all in one block
  const bool half = mdma_tail_mode == 1 && r == 2;
  // a2: the CPU writes the first h = r + 16 bytes, the MDMA the rest (a
  // multiple of 4, ending with the last byte: no tail step)
  const uint32_t h = mdma_tail_mode == 2 && r != 0 ? r + MDMA_HEAD_BYTES : 0;
  // the MDMA's first step: n - h bytes from data + h (a2), else from data
  const uint32_t m = h ? n - h : half ? n : n & ~3U;
  memcpy(mdma_buf, data + h, n - h); // mdma_buf stays aligned for 32-bit accesses
  SCB_CleanDCache_by_Addr((uint32_t*)mdma_buf, (n - h + 31) & ~31U);
  uint32_t clar = 0;
  if (!h && n > m) {
    // second step: the last 1..3 bytes, byte accesses (SSIZE, DSIZE,
    // SINCOS 00), source incremented, DR fixed, one buffer transfer of all
    // of them on the next FTF; the MDMA reads this when the first block is done
    MdmaNode& t = mdma_tail_node;
    t.ctcr = (2U << MDMA_CTCR_SINC_Pos) | ((n - m - 1) << MDMA_CTCR_TLEN_Pos) | MDMA_CTCR_BWM;
    t.cbndtr = n - m;
    t.csar = (uint32_t)(mdma_buf + m);
    t.cdar = (uint32_t)&o->DR;
    t.cbrur = 0;
    t.clar = 0; // last item
    t.ctbr = MDMA_REQUEST_OCTOSPI1_FIFO_TH << MDMA_CTBR_TSEL_Pos;
    t.reserved = 0;
    t.cmar = 0;
    t.cmdr = 0;
    SCB_CleanDCache_by_Addr((uint32_t*)&t, sizeof(t));
    clar = (uint32_t)&t;
  }
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, 0U); // FMODE 00 = indirect write
  uint32_t t0 = millis();
  const uint32_t ideal = phase_ideal(n, true);
  // a2: the channel is enabled only after the head is in the FIFO (see
  // mdma_enable); then 14 bytes are free, so its first request comes once
  // the bus has taken 2 bytes
  mdma_start((uint32_t)mdma_buf, (uint32_t)&o->DR, m, true, clar, FIFO_THRESHOLD, half ? 1 : 2, !h);
  // start time before the transfer starts: taken after it, an interrupt in
  // between made the start late (negative excess, seen at 75 MHz)
  const uint32_t start = DWT->CYCCNT;
  if (h) {
    // a2 head: into the empty FIFO (32 bytes), so no waiting; the first
    // write starts the transfer. The r odd bytes first, then 16 as words.
    uint32_t k = 0;
    if (r & 1U) {
      *(__IO uint8_t*)&o->DR = data[k++];
    }
    if (r & 2U) {
      uint16_t hw;
      memcpy(&hw, data + k, 2); // little-endian: byte k goes out first
      *(__IO uint16_t*)&o->DR = hw;
      k += 2;
    }
    for (; k < h; k += 4) {
      uint32_t w;
      memcpy(&w, data + k, 4);
      *(__IO uint32_t*)&o->DR = w;
    }
  }
  SET_BIT(o->CR, OCTOSPI_CR_DMAEN); // FTF is set: the MDMA starts (a0/a1: its first word starts the transfer)
  if (h) {
    mdma_enable();
  }
  mdma_quiet_wait(start, ideal);
  bool stalled = false, seen = false;
  // the stall counter's "moved < len" also holds in the second step (its
  // BNDT is 1..3), so an empty FIFO before the last bytes still counts
  bool ok = mdma_wait(true, m, t0, &stalled, &seen, fill_mode == FILL_MDMA);
  fifo_empty_xfers += seen;
  if (!ok) {
    mdma_stop();
    return false;
  }
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (millis() - t0 > OSPI_TIMEOUT_MS) {
      note_fail("write: TC wait", n, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      mdma_stop();
      return false;
    }
  }
  phase_record(time_wr, start, DWT->CYCCNT, ideal);
  mdma_stop();
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  return true;
}

static bool ospi_receive_mdma(uint8_t* data, uint32_t n)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("read: state not CMD_CFG", 0, 0, millis());
    return false;
  }
  OCTOSPI_TypeDef* o = hospi.Instance;
  const uint32_t m = n & ~3U; // the MDMA's part
  uint32_t ar = o->AR, ir = o->IR;
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, OCTOSPI_CR_FMODE_0); // 01 = indirect read
  const uint32_t ideal = phase_ideal(n, false);
  mdma_start((uint32_t)&o->DR, (uint32_t)mdma_buf, m, false, 0, mdma_rd_req);
  SET_BIT(o->CR, OCTOSPI_CR_DMAEN);
  const uint32_t start = DWT->CYCCNT; // before the start (see ospi_transmit_mdma)
  if (o->CCR & OCTOSPI_CCR_ADMODE) {
    o->AR = ar; // starts the transfer
  }
  else {
    o->IR = ir;
  }
  uint32_t t0 = millis();
  mdma_quiet_wait(start, ideal);
  bool stalled = false, seen = false;
  // end of the read = TCF (the last byte off the bus), not the MDMA being
  // done: so the timing shows CLK stalls only, not the MDMA emptying the
  // FIFO after the bus has finished
  uint32_t t_tc = 0;
  bool tc_seen = false;
  bool ok = mdma_wait(false, m, t0, &stalled, &seen, fill_mode == FILL_MDMA, &t_tc, &tc_seen);
  fifo_full_xfers += seen;
  while (ok && !(o->SR & OCTOSPI_SR_TCF)) {
    if (millis() - t0 > OSPI_TIMEOUT_MS) {
      note_fail("read: TC wait", m, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      ok = false;
    }
  }
  if (ok) {
    phase_record(time_rd, start, tc_seen ? t_tc : DWT->CYCCNT, ideal);
  }
  mdma_stop(); // before the CPU reads the last bytes: FTF is still set for them
  if (!ok) {
    return false;
  }
  for (uint32_t k = m; k < n; k++) {
    data[k] = *(__IO uint8_t*)&o->DR;
  }
  SCB_InvalidateDCache_by_Addr((uint32_t*)mdma_buf, (m + 31) & ~31U);
  memcpy(data, mdma_buf, m);
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  return true;
}

void setup()
{
  Serial.begin(115200);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(PIN_AU_DRQ, INPUT_PULLDOWN); // idle (waiting) when the Au is not connected
  Serial.println("Nucleo_OSPI_DTR: AU on OCTOSPI1, OCTOSPIM port 1, DTR data");
  // DWT cycle counter for the u2/u3 data phase timing (PhaseTime)
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55; // Cortex-M7: unlock the DWT registers
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  time_reset();
  if (!prbs_selftest()) {
    Serial.println("PRBS table self-test failed");
    digitalWrite(LED_RED, HIGH);
  }
  init_pins();
  if (!set_clk(START_CLK_MHZ)) {
    Serial.println("OCTOSPI setup failed");
    digitalWrite(LED_RED, HIGH);
  }
}

void loop()
{
  // wait for data ready from the Au, or a 't' command
  wait_sdata();
  transaction();
}

// One exchange: read the Au's data, then send the fox text (or with e1 the
// data just read). TX/RX are printed afterwards, so TX is what was sent.
static void transaction()
{
  size_t count = strlen(tqbf); // 196: even, as octal DTR without DQS needs
  if (need_warmup && warmup_bytes) {
    // throwaway read (see need_warmup); the Au just returns its buffer
    if (!(ospi_cmd(read_op(), dummy, warmup_bytes, use_dqs)
          && ospi_receive(rxbuf))) {
      HAL_OSPI_Abort(&hospi);
    }
  }
  need_warmup = false;
  memset(txbuf, 0xff, sizeof(txbuf)); // also the write padding
  memcpy(txbuf, tqbf, count);
  memset(rxbuf, 0, sizeof(rxbuf));
  auto st = micros();
  bool ok = ospi_cmd(read_op(), dummy, count, use_dqs)
    && ospi_receive(rxbuf);
  if (ok && echo_mode) {
    memcpy(txbuf, rxbuf, count); // the padding after it stays 0xFF
  }
  ok = ok
    && ospi_cmd(write_op(), 0, count + write_pad(), false)
    && ospi_transmit(txbuf);
  auto et = micros();
  digitalToggle(LED_GREEN);
  if (!ok) {
    // 1 = timeout, 2 = transfer, 0x10 = invalid sequence (driver still busy)
    Serial.println("OCTOSPI transfer failed, HAL error 0x" + String(HAL_OSPI_GetError(&hospi), HEX));
    // Without this the driver stays busy after a timeout and refuses every
    // later transfer with error 0x10.
    HAL_OSPI_Abort(&hospi);
    digitalWrite(LED_RED, HIGH);
    return;
  }
  digitalWrite(LED_RED, LOW);
#ifdef DEBUG
  Serial.print("TX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(txbuf[i]);
  }
  Serial.println();
  Serial.print("RX: ");
  for (size_t i = 0; i < count; i++) {
    print_hex(rxbuf[i]);
  }
  Serial.println();
#endif
  auto tt = et - st;
  Serial.println("Elapsed: " + String(tt) + " micros for " + String(2 * count) + " bytes, per byte: " + String((float)tt / (float)(2 * count), 3) + " micros");
}

// ------------------------------------------------------------- loopback test
// The Au's loop opcodes (its normal opcode + 0x10): a loop write stores the
// data like a write but doesn't echo it to the serial port or touch DRQ; a
// loop read returns what the last write stored.

static bool loop_write(uint8_t* data, uint32_t n)
{
  // data must have write_pad() bytes of 0xFF after n
  return ospi_cmd(write_op() + 0x10, 0, n + write_pad(), false)
    && ospi_transmit(data);
}

static bool loop_read(uint8_t* data, uint32_t n)
{
  memset(data, 0, n);
  return ospi_cmd(read_op() + 0x10, dummy, n, use_dqs)
    && ospi_receive(data);
}

static uint32_t mix32(uint32_t x)
{
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}

// the data of transfer i: xorshift32, seeded from loop_seed and i
static void loop_data_seed(uint32_t seed, uint32_t i, uint8_t* p, uint32_t n)
{
  uint32_t s = mix32(seed * 0x9E3779B9U + i);
  if (s == 0) {
    s = 1;
  }
  for (uint32_t k = 0; k < n; k += 4) {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    for (uint32_t b = 0; b < 4 && k + b < n; b++) {
      p[k + b] = s >> (8 * b);
    }
  }
}

static void loop_data(uint32_t i, uint8_t* p, uint32_t n)
{
  loop_data_seed(loop_seed, i, p, n);
}

static void print_bytes(const char* prefix, const uint8_t* p, uint32_t n)
{
  Serial.print(prefix);
  for (uint32_t k = 0; k < n; k++) {
    print_hex(p[k]);
  }
  Serial.println();
}

// One error line:
//   ERR <i> <kind>: <bad> bytes wrong (<first>..<last>), byte <first> got xx want yy, bits xx[, <shape>]
// bits: all bits that were wrong in any byte, ORed (8 lines: bit n = IOn).
static void loop_report(uint32_t i, const char* kind, const uint8_t* got, const uint8_t* want, uint32_t n)
{
  uint32_t first = n, last = 0, bad = 0;
  uint8_t bits = 0;
  for (uint32_t k = 0; k < n; k++) {
    if (got[k] != want[k]) {
      if (first == n) {
        first = k;
      }
      last = k;
      bad++;
      bits |= got[k] ^ want[k];
    }
  }
  if (bad == 0) {
    return;
  }
  bool all_ff = true, late = first > 0, early = true;
  for (uint32_t k = first; k < n; k++) {
    all_ff = all_ff && got[k] == 0xFF;
    late = late && got[k] == want[k - 1];
    early = early && (k + 1 >= n || got[k] == want[k + 1]);
  }
  Serial.print("ERR " + String(i) + " " + kind + ": " + String(bad) + " bytes wrong (" + String(first) + ".." + String(last) + "), byte " + String(first) + " got ");
  print_hex(got[first]);
  Serial.print(" want ");
  print_hex(want[first]);
  Serial.print(", bits ");
  print_hex(bits);
  if (bad > 1) {
    Serial.print(all_ff ? ", all FF from there on" : late ? ", one byte late from there on" : early ? ", one byte early from there on" : "");
  }
  Serial.println();
}

static void report_xfer(uint32_t i)
{
  uint32_t sr_now = hospi.Instance->SR;
  Serial.print("ERR " + String(i) + " XFER: HAL error 0x" + String(HAL_OSPI_GetError(&hospi), HEX));
  if (ospi_fail.step[0]) {
    const uint32_t sr = ospi_fail.sr;
    Serial.print(" in " + String(ospi_fail.step) + " after " + String(ospi_fail.ms) + " ms, "
                 + String(ospi_fail.done) + "/" + String(ospi_fail.len) + " bytes, SR ");
    print_hex32(sr);
    Serial.print(" (BUSY " + String((sr & OCTOSPI_SR_BUSY) ? 1 : 0)
                 + " FLEVEL " + String((sr & OCTOSPI_SR_FLEVEL) >> OCTOSPI_SR_FLEVEL_Pos)
                 + " FTF " + String((sr & OCTOSPI_SR_FTF) ? 1 : 0)
                 + " TCF " + String((sr & OCTOSPI_SR_TCF) ? 1 : 0)
                 + " TEF " + String((sr & OCTOSPI_SR_TEF) ? 1 : 0) + "), now ");
    print_hex32(sr_now);
  }
  else {
    Serial.print(" (step unknown)");
  }
  Serial.println();
  ospi_fail.step = "";
  HAL_OSPI_Abort(&hospi);
}

// throwaway read after a setup (see need_warmup)
static void warmup()
{
  if (need_warmup && warmup_bytes) {
    if (!(ospi_cmd(read_op() + 0x10, dummy, warmup_bytes, use_dqs)
          && ospi_receive(rxbuf))) {
      HAL_OSPI_Abort(&hospi);
    }
  }
  need_warmup = false;
}

// One loopback transfer (m0): loop write, loop read, compare; on a mismatch
// a second read tells READ / WRITE / READ2 apart (see loop_run). Returns the
// error kind, nullptr if the transfer was good.
static void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n);
static uint32_t xfer_seed(uint32_t i);

static const char* xfer_loop(uint32_t i, uint32_t n)
{
  if (loop_mode == MODE_LOOP_PRBS) {
    prbs_fill(xfer_seed(i), txbuf, n); // the bytes m2 would send
  }
  else {
    loop_data(i, txbuf, n);
  }
  if (!(loop_write(txbuf, n) && loop_read(rxbuf, n))) {
    report_xfer(i);
    return "XFER";
  }
  if (memcmp(rxbuf, txbuf, n) == 0) {
    return nullptr;
  }
  bool ok2 = loop_read(rxbuf2, n);
  if (!ok2) {
    HAL_OSPI_Abort(&hospi);
  }
  const char* kind;
  if (ok2 && memcmp(rxbuf2, txbuf, n) == 0) {
    kind = "READ";
  }
  else if (ok2 && memcmp(rxbuf2, rxbuf, n) == 0) {
    kind = "WRITE";
  }
  else {
    kind = "READ2";
  }
  loop_report(i, kind, rxbuf, txbuf, n);
  if (loop_dump) {
    print_bytes("GOT: ", rxbuf, n);
    print_bytes("WANT: ", txbuf, n);
    print_bytes("AGAIN: ", rxbuf2, n);
  }
  return kind;
}

// ------------------------------------------------------------- PRBS tests
// The Au's PRBS data (its README, "PRBS"): a 32-bit Galois LFSR, mask
// 0x80200003, seed 0 = 0xFFFFFFFF; each byte is the low byte of the state,
// then the state advances 8 steps. 8 steps of a right-shifting Galois LFSR
// = (s >> 8) ^ (8 steps of the low byte alone), hence the table.
constexpr uint32_t PRBS_TAPS = 0x80200003;
static uint32_t prbs_tab[256];

static uint32_t prbs_step8_slow(uint32_t s)
{
  for (int k = 0; k < 8; k++) {
    s = (s >> 1) ^ ((s & 1) ? PRBS_TAPS : 0);
  }
  return s;
}

// builds the table, then checks it against the bit-by-bit definition
static bool prbs_selftest()
{
  for (uint32_t v = 0; v < 256; v++) {
    prbs_tab[v] = prbs_step8_slow(v);
  }
  uint32_t a = 0x12345678, b = a;
  for (int k = 0; k < 4096; k++) {
    a = prbs_step8_slow(a);
    b = (b >> 8) ^ prbs_tab[b & 0xFF];
    if (a != b) {
      return false;
    }
  }
  return true;
}

static void prbs_fill(uint32_t seed, uint8_t* p, uint32_t n)
{
  uint32_t s = seed ? seed : 0xFFFFFFFF;
  for (uint32_t k = 0; k < n; k++) {
    p[k] = s;
    s = (s >> 8) ^ prbs_tab[s & 0xFF];
  }
}

// The seed of transfer i (the Au maps 0 like prbs_fill). Always even: in
// octal DTR the OCTOSPI clears address bit 0 (RM0468 25.4.8: "the given
// starting address ... must be even"; on hardware also with DQS on), so an
// odd seed reached the Au as seed - 1.
// The seed goes out as the address, and with DEVSIZE 32 an indirect
// transfer whose address + length passes 0xFFFFFFFF is an invalid access:
// the OCTOSPI sets TEF and never ends the data phase, so the transfer timed
// out (seed 1 transfer 1109269, seed 0xFFFFFFCA). Seeds in the top 1 KB
// get their top bit cleared; all others are unchanged.
static uint32_t xfer_seed_of(uint32_t seed, uint32_t i)
{
  uint32_t s = mix32(seed * 0x9E3779B9U + i) & ~1U;
  if (s > 0xFFFFFFFFU - 1024) {
    s &= 0x7FFFFFFFU;
  }
  return s;
}

static uint32_t xfer_seed(uint32_t i)
{
  return xfer_seed_of(loop_seed, i);
}

// the data of harvested transfer k: what it sent when it failed
static void harvest_fill(uint32_t k, uint8_t* p, uint32_t n)
{
  const Harvested& h = harv[k];
  if (h.prbs) {
    prbs_fill(xfer_seed_of(h.seed, h.i), p, n);
  }
  else {
    loop_data_seed(h.seed, h.i, p, n);
  }
}

// h<seed>:<i> | hp<seed>:<i> | hc | h | h?  (see the top of this file)
static void harvest_cmd(const char* a)
{
  if (a[0] == 0 || a[0] == '?') {
    Serial.println("harvest: " + String(harv_count) + " transfers");
    return;
  }
  if (a[0] == 'c') {
    harv_count = 0;
    Serial.println("harvest: " + String(harv_count) + " transfers");
    return;
  }
  const bool prbs = a[0] == 'p';
  if (prbs) {
    a++;
  }
  const char* colon = strchr(a, ':');
  if (!colon || !isdigit((unsigned char)a[0]) || !isdigit((unsigned char)colon[1])) {
    Serial.println("harvest: must be h<seed>:<i>, hp<seed>:<i>, hc or h?");
    return;
  }
  if (harv_count >= HARV_MAX) {
    Serial.println("harvest: list full (" + String(HARV_MAX) + " transfers)");
    return;
  }
  harv[harv_count++] = { (uint32_t)strtoul(a, nullptr, 10), (uint32_t)strtoul(colon + 1, nullptr, 10), prbs };
}

static uint8_t prbs_write_op() { return 0xA0 | lines; }
static uint8_t prbs_read_op() { return 0xB0 | lines; }
static uint8_t status_op() { return 0xC0 | lines; }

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

static uint32_t be32(const uint8_t* p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint32_t be16(const uint8_t* p) { return p[0] << 8 | p[1]; }

// one status read; false if the transfer failed or the marker is wrong
static bool status_read_raw(uint8_t* b)
{
  memset(b, 0, STATUS_LEN);
  bool ok = ospi_cmd(status_op(), dummy, STATUS_LEN, use_dqs)
    && ospi_receive(b);
  if (!ok) {
    HAL_OSPI_Abort(&hospi);
  }
  return ok && b[11] == 0x5A;
}

// Read the status (up to 3 tries). With confirm, two reads in a row must
// return the same bytes: the status travels over the same bus, and a read
// error in it must not be taken for a write error.
static bool read_status(AuStatus& st, bool confirm)
{
  uint8_t a[STATUS_LEN], b[STATUS_LEN];
  for (int t = 0; t < 3; t++) {
    if (!status_read_raw(a)) {
      continue;
    }
    if (confirm && !(status_read_raw(b) && memcmp(a, b, STATUS_LEN) == 0)) {
      continue;
    }
    st.seed = be32(a);
    st.cnt = be16(a + 4);
    st.bad = be16(a + 6);
    st.first = be16(a + 8);
    st.bits = a[10];
    st.xfers = be32(a + 12);
    st.badx = be32(a + 16);
    memcpy(st.taps, a + 20, 8);
    st.clk_tap = a[28];
    return true;
  }
  return false;
}

static void report_seed(uint32_t sent, uint32_t got)
{
  Serial.print("SEED: sent ");
  print_hex32(sent);
  Serial.print(", the Au got ");
  print_hex32(got);
  Serial.println();
}

// One PRBS read (m1, and calibrate with quiet): the Au sends the PRBS of
// the transfer's seed, the Nucleo compares. On a mismatch (not quiet) a
// status read tells whether the Au got the right seed.
static const char* xfer_prbs_read(uint32_t i, uint32_t n, bool quiet)
{
  uint32_t seed = xfer_seed(i);
  prbs_fill(seed, txbuf, n); // expected
  memset(rxbuf, 0, n);
  if (!(ospi_cmd(prbs_read_op(), dummy, n, use_dqs, true, seed)
        && ospi_receive(rxbuf))) {
    if (quiet) {
      HAL_OSPI_Abort(&hospi);
    }
    else {
      report_xfer(i);
    }
    return "XFER";
  }
  if (memcmp(rxbuf, txbuf, n) == 0) {
    return nullptr;
  }
  if (quiet) {
    return "READ";
  }
  AuStatus st;
  const char* kind = "READ";
  bool st_ok = read_status(st, true);
  if (st_ok && st.seed != seed) {
    kind = "SEED";
  }
  loop_report(i, kind, rxbuf, txbuf, n);
  if (st_ok && st.seed != seed) {
    report_seed(seed, st.seed);
  }
  if (loop_dump) {
    print_bytes("GOT: ", rxbuf, n);
    print_bytes("WANT: ", txbuf, n);
  }
  return kind;
}

// One PRBS write (m2): the Nucleo sends the PRBS of the transfer's seed,
// the Au compares; then the Au's status says how it went.
static const char* xfer_prbs_write(uint32_t i, uint32_t n)
{
  uint32_t seed = xfer_seed(i);
  prbs_fill(seed, txbuf, n); // the padding after n stays 0xFF
  if (!(ospi_cmd(prbs_write_op(), 0, n + write_pad(), false, true, seed)
        && ospi_transmit(txbuf))) {
    report_xfer(i);
    return "XFER";
  }
  AuStatus st;
  if (read_status(st, false) && st.seed == seed && st.cnt == n && st.bad == 0) {
    return nullptr;
  }
  // something looks wrong: only believe a status that reads the same twice
  if (!read_status(st, true)) {
    Serial.println("ERR " + String(i) + " STATUS: no two status reads agreed, write result unknown");
    return "STATUS";
  }
  if (st.seed != seed) {
    Serial.println("ERR " + String(i) + " SEED: the Au checked another seed (address phase or opcode wrong)");
    report_seed(seed, st.seed);
    return "SEED";
  }
  if (st.cnt == n && st.bad == 0) {
    return nullptr; // the first status read was wrong, the write was fine
  }
  Serial.print("ERR " + String(i) + " WRITE: " + String(st.bad) + " bytes wrong of " + String(st.cnt) + " checked (sent " + String(n) + ")");
  if (st.first != 0xFFFF) {
    Serial.print(", byte " + String(st.first) + " want ");
    print_hex(txbuf[st.first < n ? st.first : 0]);
  }
  Serial.print(", bits ");
  print_hex(st.bits);
  Serial.println();
  if (loop_dump) {
    // what the Au stored (a loop read: may have read errors of its own)
    bool ok = loop_read(rxbuf2, n);
    if (!ok) {
      HAL_OSPI_Abort(&hospi);
    }
    print_bytes("GOT: ", rxbuf2, n);
    print_bytes("WANT: ", txbuf, n);
  }
  return "WRITE";
}

// error kinds per mode, in the order END prints them
static const char* const kinds_loop[] = { "READ", "WRITE", "READ2", "XFER", nullptr };
static const char* const kinds_prbs_read[] = { "READ", "SEED", "XFER", nullptr };
static const char* const kinds_prbs_write[] = { "WRITE", "SEED", "STATUS", "XFER", nullptr };
static const char* const* const mode_kinds[] = { kinds_loop, kinds_prbs_read, kinds_prbs_write, kinds_loop };

// Run `count` transfers of the mode set with m<n> (0 = until a character
// arrives). Output:
//   LOOP: <count> transfers of <n> bytes, seed <seed>, <lines> line(s), mode <mode>
//   ERR <i> <KIND>: ...  per bad transfer. Kinds:
//     m0 loop        READ   the first read was wrong, a second read was right
//                    WRITE  both reads returned the same wrong data: the Au
//                           stored it wrong, or a read error that repeats
//                           exactly with the same data (common on hardware:
//                           a hint, not proof)
//                    READ2  both reads wrong, differently
//     m1 PRBS read   READ, SEED (see xfer_prbs_read)
//     m2 PRBS write  WRITE, SEED, STATUS (see xfer_prbs_write)
//     all            XFER   the OCTOSPI transfer itself failed (HAL error)
//   SEED: sent <hex>, the Au got <hex>   after a SEED error
//   GOT:/WANT:[/AGAIN:] <hex>   with v1, after each ERR line
//   PROG <done> <errors> <ms>  about once a second
//   FIFO: write empty <xfers> (<events>), read full <xfers> (<events>)
//                              with u1/u2, before END: data phases in which the
//                              FIFO was seen empty/full = CLK stalls (see
//                              fifo_empty_events); counts all writes and
//                              reads of the run (status reads too)
//   TIME: write <n> ideal <ns> ns, excess min/avg/max <ns>/<ns>/<ns> ns; read ...
//                              with u1/u2/u3, before END: data phase timing of
//                              data phases of 32+ bytes (see PhaseTime)
//   END <done> <errors> <kind> <n> ... ms <ms>[ stopped]   (the mode's kinds, lower case)
static void loop_run(uint32_t count)
{
  const uint32_t n = loop_len;
  const char* const* kinds = mode_kinds[loop_mode];
  Serial.println("LOOP: " + (count ? String(count) : String("until stopped,")) + " transfers of " + String(n) + " bytes, seed " + String(loop_seed) + (loop_only ? ", only transfer " + String(loop_only) : String("")) + ", " + String(lines) + " line(s), mode " + mode_names[loop_mode]);
  warmup();
  fifo_empty_events = fifo_empty_xfers = fifo_full_events = fifo_full_xfers = 0;
  time_reset();
  digitalWrite(LED_RED, LOW);
  uint32_t errors = 0;
  uint32_t per_kind[4] = {};
  uint32_t done = 0;
  bool stopped = false;
  uint32_t t0 = millis();
  uint32_t t_prog = t0;
  memset(txbuf, 0xff, sizeof(txbuf)); // the write padding stays 0xFF
  for (uint32_t i = 0; count == 0 || i < count; i++) {
    const uint32_t x = loop_only ? loop_only : i; // the transfer whose data to use
    if (Serial.available()) {
      while (Serial.available()) {
        Serial.read();
      }
      stopped = true;
      break;
    }
    const char* kind;
    switch (loop_mode) {
    case MODE_PRBS_READ:
      kind = xfer_prbs_read(x, n, false);
      break;
    case MODE_PRBS_WRITE:
      kind = xfer_prbs_write(x, n);
      break;
    default:
      kind = xfer_loop(x, n);
      break;
    }
    if (kind) {
      errors++;
      digitalWrite(LED_RED, HIGH);
      for (int k = 0; kinds[k]; k++) {
        if (strcmp(kinds[k], kind) == 0) {
          per_kind[k]++;
        }
      }
    }
    done = i + 1;
    uint32_t now = millis();
    if (now - t_prog >= 1000) {
      t_prog = now;
      digitalToggle(LED_GREEN);
      Serial.println("PROG " + String(done) + " " + String(errors) + " " + String(now - t0));
    }
  }
  if (fill_mode != FILL_HAL) {
    auto ns = [](int64_t cyc) { return String((int32_t)(cyc * 1000000000LL / (int64_t)SystemCoreClock)); };
    auto line = [&](const char* name, const PhaseTime& t) {
      if (t.count == 0) {
        return String(name) + " none";
      }
      return String(name) + " " + String(t.count) + " ideal " + ns(t.ideal) + " ns, excess min/avg/max "
        + ns(t.min) + "/" + ns(t.sum / t.count) + "/" + ns(t.max) + " ns";
    };
    Serial.println("TIME: " + line("write", time_wr) + "; " + line("read", time_rd));
  }
  if (fill_mode == FILL_CPU || fill_mode == FILL_MDMA) {
    Serial.println("FIFO: write empty " + String(fifo_empty_xfers) + " (" + String(fifo_empty_events)
                   + "), read full " + String(fifo_full_xfers) + " (" + String(fifo_full_events) + ")");
  }
  String end = "END " + String(done) + " " + String(errors);
  for (int k = 0; kinds[k]; k++) {
    String name = kinds[k];
    name.toLowerCase();
    end += " " + name + " " + String(per_kind[k]);
  }
  Serial.println(end + " ms " + String(millis() - t0) + (stopped ? " stopped" : ""));
}

// Crafted read-calibration data (cp<n>): worst cases for 8-line reads,
// which random data hits only about once in a million transfers (found at
// 80 MHz: IO0 rising next to a low IO1 while six lines fall, "FC 01 DB";
// an isolated one-transfer low pulse on IO1 at byte 0). Built from 3-byte
// chunks t0 t1 t2:
//  - crosstalk, for every victim line v, victim level V and "odd" aggressor
//    s (one of the 7 other lines, or none): the victim holds V for t0 and
//    t1 while the rest switch ~V -> V -> ~V and s switches the other way
//    (V -> ~V -> ~V); at t2 the victim switches too. 8 x 2 x 8 = 128 chunks.
//  - isolated pulses, for every line v and level P: all lines P, then v
//    alone ~P for one transfer, then all P again. 8 x 2 = 16 chunks.
// The Nucleo stores a buffer with a loop write and reads it back, so the
// Au needs nothing new. Buffers (variants) 0..7: byte 0 is FF with line k
// low (an isolated pulse right after the FF preamble), byte 1 FF, then 84
// chunks from chunk 18k on (wrapping), starting at byte 2 for even k and
// byte 3 for odd k (both byte parities), the rest pseudo-random.
// Then the generic families used in link and DDR training:
//  8  PRBS7 per line (x^7 + x^6 + 1, ITU-T O.150): 256 bits per line hold
//     the 127-bit sequence twice, so every 7-bit history occurs on every
//     line (ISI); line l starts 16 l bits later, so neighbours are
//     uncorrelated.
//  9  the same inverted.
//  10 simultaneous switching: 00/FF and 55/AA toggling, walking 1s and 0s,
//     single lines against a quiet bus (byte 0 = 00: all lines fall right
//     after the preamble).
//  11 long runs then one transition: 13 transfers at one level, then all
//     lines, or one line, switch (00 -> FF, FF -> 00, 00 -> line l,
//     FF -> all but line l).
constexpr uint32_t PAT_CHUNKS = 144;
constexpr uint32_t PAT_VARIANTS = 12;
constexpr uint32_t PAT_LEN = 256;

static void pattern_chunk(uint32_t c, uint8_t* t)
{
  if (c < 128) {
    const uint32_t v = c >> 4;          // victim
    const uint32_t V = (c >> 3) & 1;    // its level
    const uint32_t sa = c & 7;          // odd aggressor: line sa, or none if sa == v
    const uint8_t vb = 1u << v;
    const uint8_t sb = sa == v ? 0 : 1u << sa;
    const uint8_t rest = (uint8_t)~(vb | sb);
    const uint8_t hi = V ? 0xFF : 0x00, lo = (uint8_t)~hi; // V and ~V on all lines
    t[0] = (lo & rest) | (hi & sb) | (hi & vb);
    t[1] = (hi & rest) | (lo & sb) | (hi & vb);
    t[2] = lo;
  }
  else {
    const uint32_t v = (c - 128) >> 1;
    const uint8_t P = ((c - 128) & 1) ? 0xFF : 0x00;
    t[0] = P;
    t[1] = P ^ (uint8_t)(1u << v);
    t[2] = P;
  }
}

// bit i (0..126) of PRBS7, x^7 + x^6 + 1, from all ones
static uint8_t prbs7_bit(uint32_t i)
{
  static uint8_t seq[127];
  static bool init = false;
  if (!init) {
    uint32_t r = 0x7F;
    for (uint32_t k = 0; k < 127; k++) {
      const uint32_t b = ((r >> 6) ^ (r >> 5)) & 1;
      seq[k] = b;
      r = ((r << 1) | b) & 0x7F;
    }
    init = true;
  }
  return seq[i % 127];
}

static void pattern_generic(uint32_t k, uint8_t* p)
{
  uint32_t at = 0;
  auto put = [&](uint8_t b) {
    if (at < PAT_LEN) {
      p[at++] = b;
    }
  };
  switch (k) {
  case 8:
  case 9:
    for (uint32_t i = 0; i < PAT_LEN; i++) {
      uint8_t b = 0;
      for (uint32_t l = 0; l < 8; l++) {
        b |= prbs7_bit(i + 16 * l) << l;
      }
      put(k == 9 ? (uint8_t)~b : b);
    }
    break;
  case 10:
    for (int i = 0; i < 32; i++) { put(0x00); put(0xFF); }
    for (int i = 0; i < 32; i++) { put(0x55); put(0xAA); }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) { put(1u << l); }
    }
    for (int r = 0; r < 4; r++) {
      for (int l = 0; l < 8; l++) { put((uint8_t)~(1u << l)); }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) { put(0x00); put(1u << l); }
    }
    for (int r = 0; r < 2; r++) {
      for (int l = 0; l < 8; l++) { put(0xFF); put((uint8_t)~(1u << l)); }
    }
    break;
  default: // 11
    for (int seg = 0; seg < 18; seg++) {
      uint8_t run, last;
      if (seg == 0) { run = 0x00; last = 0xFF; }
      else if (seg == 1) { run = 0xFF; last = 0x00; }
      else if (seg < 10) { run = 0x00; last = 1u << (seg - 2); }
      else { run = 0xFF; last = (uint8_t)~(1u << (seg - 10)); }
      for (int i = 0; i < 13; i++) { put(run); }
      put(last);
    }
    while (at < PAT_LEN) { put(0xFF); }
    break;
  }
}

// g<L> (L > 0) or g<before>:<after>[:<k>[:<hex>]]: instead of the 12 buffers,
// cp<n> reads 4 buffers that each hold the real bytes 171-before ..
// 171+after of seed 1 transfer 4366010 at their own place (byte 171 = 01
// between FC and DB: IO1 read as 1 at y77 every time, y78 1 in 3), with
// different pseudo-random bytes around them. g<L> = g<L>:<L>; L >= 171 is
// the whole transfer (as --only). With k (signed), byte 171+k is inverted
// (all 8 bits; random would keep a needed bit half the time), or with a
// hex mask only those lines are flipped. Shows which part of the context
// the failure needs.
constexpr uint32_t CTX_T = 4366010;
constexpr uint32_t CTX_BYTE = 171;
constexpr uint32_t CTX_VARIANTS = 4;

static void context_fill(uint32_t k, uint8_t* p)
{
  static uint8_t real[PAT_LEN];
  loop_data_seed(1, CTX_T, real, PAT_LEN);
  loop_data_seed(0xBAC60000U + k, 0, p, PAT_LEN); // the surroundings
  const uint32_t a = ctx_before >= CTX_BYTE ? 0 : CTX_BYTE - ctx_before;
  const uint32_t b = CTX_BYTE + ctx_after >= PAT_LEN ? PAT_LEN - 1 : CTX_BYTE + ctx_after;
  memcpy(p + a, real + a, b - a + 1);
  if (ctx_ko) {
    const int32_t at = (int32_t)CTX_BYTE + ctx_ko_at;
    if (at >= 0 && at < (int32_t)PAT_LEN) {
      p[at] = real[at] ^ ctx_ko_mask;
    }
  }
}

// "bytes 167..175 real (C7 50 81 FC [01] DB FE 0F AB), byte 168 inverted"
static String context_desc()
{
  if (!pat_ctx) {
    return "off (the 12 buffers)";
  }
  static uint8_t real[PAT_LEN];
  loop_data_seed(1, CTX_T, real, PAT_LEN);
  const uint32_t a = ctx_before >= CTX_BYTE ? 0 : CTX_BYTE - ctx_before;
  const uint32_t b = CTX_BYTE + ctx_after >= PAT_LEN ? PAT_LEN - 1 : CTX_BYTE + ctx_after;
  String d = "bytes " + String(a) + ".." + String(b) + " of seed 1 transfer " + String(CTX_T) + " real";
  if (b - a <= 16) {
    d += " (";
    for (uint32_t q = a; q <= b; q++) {
      const char* hx = "0123456789ABCDEF";
      if (q > a) d += " ";
      if (q == CTX_BYTE) d += "[";
      d += hx[real[q] >> 4];
      d += hx[real[q] & 15];
      if (q == CTX_BYTE) d += "]";
    }
    d += ")";
  }
  if (ctx_ko) {
    d += ", byte " + String((int32_t)CTX_BYTE + ctx_ko_at);
    if (ctx_ko_mask == 0xFF) {
      d += " inverted";
    }
    else {
      d += " lines";
      for (uint32_t l = 0; l < 8; l++) {
        if (ctx_ko_mask >> l & 1) {
          d += " IO" + String(l);
        }
      }
      d += " flipped";
    }
  }
  return d;
}

static void pattern_fill(uint32_t k, uint8_t* p)
{
  if (pat_ctx) {
    context_fill(k, p);
    return;
  }
  if (k >= 8) {
    pattern_generic(k, p);
    return;
  }
  loop_data(0xC0DE0000U + k, p, PAT_LEN); // pseudo-random background
  p[0] = (uint8_t)~(1u << (k & 7));
  p[1] = 0xFF;
  uint32_t at = 2 + (k & 1);
  for (uint32_t m = 0; m < 84 && at + 3 <= PAT_LEN; m++, at += 3) {
    pattern_chunk((18 * k + m) % PAT_CHUNKS, p + at);
  }
}

// Calibrate the delay block for reads: for y1..y128 at the current k, up to
// per_y reads of loop_len bytes (a y stops early after 10 bad
// transfers or a failed transfer), then set y to the middle of the longest
// run of y values without a bad transfer. Only reads depend on y.
//  - c<n>: PRBS reads (fresh data per read, tests nothing else).
//  - cp<n>: reads of the 12 buffers above (pattern_fill), stored once
//    per y and variant with a loop write (writes don't depend on y, so a
//    write error would show at every y). 256 bytes, meant for 8 lines.
//    Also counts the bad reads per IO line.
//  - ch<n>: the same with the harvested transfers (harvest_fill) as the
//    buffers, loop_len bytes each, per_y reads of each of them per y.
// Any character received stops it (y is then left as it was). Output:
//   CAL: k<k>, y1..y128, <per_y> PRBS|pattern reads of <n> bytes per y, ...
//   CAL: k<k>, y1..y128, <per_y> reads of each of <h> harvested transfers ...
//   CALY <y> <bad> <done>[ <IO0> .. <IO7>]   per y (cp, ch: bad reads per line)
//   CAL: clean y<a>..y<b> (<w> values) at k<k>, set y<c>[, note]
//   CAL: no clean y at k<k>, y stays <y>  |  CAL: stopped, y stays <y>
//   CAL: no harvested transfers (h<seed>:<i>), y stays <y>
//   CAL END
// followed by the CLK:/Bus:/Loop: settings lines.
static void calibrate(uint32_t per_y, CalSource src)
{
  const bool pattern = src != CAL_PRBS; // stored buffers, loop reads
  if (per_y == 0) {
    per_y = src == CAL_HARVEST ? 100 : 1000;
  }
  const uint32_t n = src == CAL_PATTERN ? PAT_LEN : loop_len;
  const uint32_t old_y = dly_setting;
  if (src == CAL_HARVEST && harv_count == 0) {
    Serial.println("CAL: no harvested transfers (h<seed>:<i>), y stays " + String(old_y));
    Serial.println("CAL END");
    return;
  }
  if (src == CAL_HARVEST) {
    Serial.println("CAL: k" + String(dly_tap) + ", y1..y128, " + String(per_y) + " reads of each of " + String(harv_count) + " harvested transfers of " + String(n) + " bytes per y, " + String(lines) + " line(s), " + String(clk_mhz) + " MHz, DQS " + (use_dqs ? "on" : "off"));
  }
  else {
    Serial.println("CAL: k" + String(dly_tap) + ", y1..y128, " + String(per_y) + (pattern ? " pattern" : " PRBS") + " reads of " + String(n) + " bytes per y, " + String(lines) + " line(s), " + String(clk_mhz) + " MHz, DQS " + (use_dqs ? "on" : "off"));
  }
  if (src == CAL_PATTERN && pat_ctx) {
    Serial.println("CAL: patterns: " + context_desc() + ", in " + String(CTX_VARIANTS) + " random surroundings");
  }
  if (src == CAL_PATTERN && lines != 8) {
    Serial.println("CAL: note: the patterns are made for 8 lines");
  }
  static uint32_t bad[129];
  bool stopped = false;
  memset(txbuf, 0xff, sizeof(txbuf));
  uint32_t y;
  for (y = 1; y <= 128; y++) {
    if (Serial.available()) {
      while (Serial.available()) {
        Serial.read();
      }
      stopped = true;
      break;
    }
    dly_setting = y;
    set_clk(clk_mhz, true); // a full OCTOSPI reset, needed after failed reads
    need_warmup = true;
    warmup();
    uint32_t b = 0, j = 0;
    uint32_t per_line[8] = {};
    if (!pattern) {
      while (j < per_y) {
        const char* kind = xfer_prbs_read(y * per_y + j, n, true);
        j++;
        if (kind) {
          b++;
          if (b >= 10 || strcmp(kind, "XFER") == 0) {
            break;
          }
        }
      }
    }
    else {
      bool give_up = false;
      const uint32_t nvar = src == CAL_HARVEST ? harv_count : pat_ctx ? CTX_VARIANTS : PAT_VARIANTS;
      for (uint32_t k = 0; k < nvar && !give_up; k++) {
        // txbuf[n..] stay 0xFF (write padding)
        if (src == CAL_HARVEST) {
          harvest_fill(k, txbuf, n);
        }
        else {
          pattern_fill(k, txbuf);
        }
        if (!loop_write(txbuf, n)) {
          report_xfer(y);
          b++;
          break;
        }
        // cp: per_y reads per y over all buffers; ch: per_y of each
        const uint32_t reads = src == CAL_HARVEST ? per_y : (per_y + nvar - 1) / nvar;
        for (uint32_t r = 0; r < reads; r++) {
          j++;
          if (!loop_read(rxbuf, n)) {
            report_xfer(y);
            b++;
            give_up = true;
            break;
          }
          uint8_t bits = 0;
          for (uint32_t q = 0; q < n; q++) {
            bits |= rxbuf[q] ^ txbuf[q];
          }
          if (bits) {
            b++;
            for (uint32_t l = 0; l < 8; l++) {
              per_line[l] += (bits >> l) & 1;
            }
            if (b >= 10) {
              give_up = true;
              break;
            }
          }
        }
      }
    }
    bad[y] = b;
    String row = "CALY " + String(y) + " " + String(b) + " " + String(j);
    if (pattern) {
      for (uint32_t l = 0; l < 8; l++) {
        row += " " + String(per_line[l]);
      }
    }
    Serial.println(row);
    digitalToggle(LED_GREEN);
  }
  // the longest run of clean y values
  uint32_t best_a = 0, best_len = 0, run_a = 0;
  for (uint32_t k = 1; k < y; k++) {
    if (bad[k] == 0) {
      if (run_a == 0) {
        run_a = k;
      }
      if (k - run_a + 1 > best_len) {
        best_len = k - run_a + 1;
        best_a = run_a;
      }
    }
    else {
      run_a = 0;
    }
  }
  if (stopped || best_len == 0) {
    dly_setting = old_y;
    String why = stopped ? String("stopped") : "no clean y at k" + String(dly_tap);
    Serial.println("CAL: " + why + ", y stays " + String(old_y));
  }
  else {
    uint32_t best_b = best_a + best_len - 1;
    dly_setting = (best_a + best_b) / 2;
    String note;
    if (best_b == 128) {
      note = ", the run reaches y128: its real middle may be higher, try k" + String(dly_tap + 1);
    }
    else if (best_a == 1) {
      note = ", the run starts at y1: its real middle may be lower";
    }
    Serial.println("CAL: clean y" + String(best_a) + "..y" + String(best_b) + " (" + String(best_len) + " values) at k" + String(dly_tap) + ", set y" + String(dly_setting) + note);
  }
  Serial.println("CAL END");
  set_clk(clk_mhz);
  need_warmup = true;
}

// Au input delay (opcode 0xD0): the 32-bit SDR address carries the tap in
// bits 12..8 and the lines in bits 23..16 (bit n = IOn, 0 = all), or with
// bit 24 set the tap is for the Au's CLK input. Bit 0 is not used: the
// OCTOSPI clears it in octal DTR (see xfer_seed). The Au loads the taps once
// NCS is high again. Delaying the data makes the Au sample earlier in each
// transfer, delaying CLK later (and its read data goes out later too).
constexpr uint8_t OP_SET_DELAY = 0xD0;

static bool au_set_delay(uint32_t tap, uint8_t mask, bool clk = false)
{
  uint32_t addr = (clk ? 1U << 24 : 0) | (uint32_t)mask << 16 | (tap & 31) << 8;
  bool ok = ospi_cmd(OP_SET_DELAY, 0, 0, false, true, addr);
  if (!ok) {
    HAL_OSPI_Abort(&hospi);
  }
  return ok;
}

// Skew s = data tap - CLK tap, -31..31: s >= 0 is data tap s with CLK at 0,
// s < 0 is CLK tap -s with the data at 0. Larger s = earlier sampling.
static uint32_t skew_data(int32_t s) { return s > 0 ? s : 0; }
static uint32_t skew_clk(int32_t s) { return s < 0 ? -s : 0; }

static bool au_set_skew(int32_t s)
{
  return au_set_delay(skew_data(s), 0) && au_set_delay(skew_clk(s), 0, true);
}

static void print_taps(const AuStatus& st)
{
  if (st.taps[0] == 0xFF) {
    Serial.println("Au input delay: the Au's bitstream has no input delay opcode");
    return;
  }
  Serial.print("Au input delay taps IO0..IO7:");
  for (int k = 0; k < 8; k++) {
    Serial.print(' ');
    Serial.print(st.taps[k]);
  }
  Serial.print(", CLK: ");
  Serial.println(st.clk_tap == 0xFF ? String("none (older bitstream)") : String(st.clk_tap));
}

// i<n>[:<hex mask>] (data lines) or j<n> (CLK)
static void set_input_delay(const char* arg, bool clk)
{
  char* end;
  uint32_t tap = strtoul(arg, &end, 10);
  uint32_t mask = 0;
  if (!clk && *end == ':') {
    mask = strtoul(end + 1, nullptr, 16);
  }
  if (end == arg || tap > 31 || mask > 0xFF) {
    Serial.println(clk ? "CLK delay must be 0..31 (j<tap>)" : "input delay must be 0..31, optional line mask 1..FF (i<tap>[:<hex>])");
    return;
  }
  if (!au_set_delay(tap, mask, clk)) {
    Serial.println("input delay: transfer failed");
    return;
  }
  AuStatus st;
  if (read_status(st, true)) {
    print_taps(st);
  }
  else {
    Serial.println("input delay set, but no two status reads agreed");
  }
}

// The IO lines that bad bits (the Au's status byte 10, ORed over a write)
// were on: 8 lines bit n = IOn; 4 lines both nibbles on IO0..IO3; 1 line IO0
static uint8_t bad_lines(uint8_t bits)
{
  if (lines == 8) {
    return bits;
  }
  if (lines == 4) {
    return (bits | bits >> 4) & 0x0F;
  }
  return bits ? 0x01 : 0;
}

static uint8_t active_lines() { return lines == 8 ? 0xFF : lines == 4 ? 0x0F : 0x01; }

// One PRBS write (of the given seed) for the write calibration, then the Au's status. Returns
// the IO lines with bad bits (0 = clean); a failed transfer, a lost write or
// a wrong seed counts for all lines.
static uint8_t cal_write(uint32_t seed, uint32_t n)
{
  prbs_fill(seed, txbuf, n);
  if (!(ospi_cmd(prbs_write_op(), 0, n + write_pad(), false, true, seed)
        && ospi_transmit(txbuf))) {
    HAL_OSPI_Abort(&hospi);
    return active_lines();
  }
  AuStatus st;
  if (read_status(st, false) && st.seed == seed && st.cnt == n && st.bad == 0) {
    return 0;
  }
  // only believe a bad status that reads the same twice
  if (!read_status(st, true) || st.seed != seed) {
    return active_lines();
  }
  if (st.cnt == n && st.bad == 0) {
    return 0;
  }
  uint8_t m = bad_lines(st.bits);
  return m ? m : active_lines();
}

// the longest run of k in [lo, hi] with bad(k) == 0; false if none
template <typename F>
static bool longest_clean(int32_t lo, int32_t hi, F bad, int32_t& a, int32_t& b)
{
  int32_t best_a = 0, best_len = 0, run_len = 0;
  for (int32_t k = lo; k <= hi; k++) {
    run_len = bad(k) ? 0 : run_len + 1;
    if (run_len > best_len) {
      best_len = run_len;
      best_a = k + 1 - run_len;
    }
  }
  a = best_a;
  b = best_a + best_len - 1;
  return best_len > 0;
}

// Calibrate the Au's write sampling, per IO line: for skew s = -31..31 (see
// au_set_skew; all lines move together), up to per_s PRBS writes of
// loop_len bytes, each followed by a status read that tells which lines had
// bad bits. Each line gets its own longest clean run of s and its middle;
// then the CLK tap goes to minus the earliest middle and each line's data
// tap to its middle plus the CLK tap (the line with the earliest middle gets
// data tap 0). An s stops early once every line in use has 10 bad writes.
// Any character received stops it (the taps are then set back).
// harvested (cwh<n>): instead of per_s writes with new seeds, per_s writes
// of each harvested transfer (hp<seed>:<i> only: the Au can check PRBS data
// alone), in list order; the rest is the same. loop_test.py --wauto uses
// the per-line maps and sets the final taps itself.
// Output:
//   CALW: s-31..s31 (data tap - CLK tap), <per_s> PRBS writes ...
//         (cwh: ..., <per_s> writes of each of <h> harvested PRBS transfers ...)
//   CALW <s> <bad> <done> <IO0> .. <IO7>   per s: bad writes (any line),
//                                          writes done, bad writes per line
//   CALW: all lines clean s<a>..s<b> (<w> values)    (or: no common clean s)
//   CALW: IO<k> clean s<a>..s<b> (<w> values), middle s<m>   per line in use
//   CALW: set CLK tap <c>, data taps <d0> .. <d7> (-i j<c>,i<d>:<mask>,...)[, note]
//   CALW: no clean s on IO<k>, taps set back  |  CALW: stopped, taps set back
//   Au input delay taps ...
//   CALW END
static void calibrate_write(uint32_t per_s, bool harvested)
{
  if (per_s == 0) {
    per_s = harvested ? 100 : 1000;
  }
  const uint32_t n = loop_len;
  const uint8_t used = active_lines();
  if (harvested) {
    uint32_t loops = 0;
    for (uint32_t k = 0; k < harv_count; k++) {
      loops += !harv[k].prbs;
    }
    if (harv_count == 0 || loops) {
      Serial.println(harv_count == 0 ? String("CALW: no harvested transfers (hp<seed>:<i>)")
                                     : "CALW: " + String(loops) + " harvested transfers are loopback data (h<seed>:<i>): the Au can only check PRBS writes (hp<seed>:<i>)");
      Serial.println("CALW END");
      return;
    }
    Serial.println("CALW: s-31..s31 (data tap - CLK tap), " + String(per_s) + " writes of each of " + String(harv_count) + " harvested PRBS transfers of " + String(n) + " bytes per s, " + String(lines) + " line(s), " + String(clk_mhz) + " MHz, fill " + fill_names[fill_mode] + ", per line");
  }
  else {
    Serial.println("CALW: s-31..s31 (data tap - CLK tap), " + String(per_s) + " PRBS writes of " + String(n) + " bytes per s, " + String(lines) + " line(s), " + String(clk_mhz) + " MHz, fill " + fill_names[fill_mode] + ", per line");
  }
  const uint32_t total = harvested ? per_s * harv_count : per_s; // writes per s
  warmup();
  AuStatus st = {};
  if (!read_status(st, true) || st.taps[0] > 31 || st.clk_tap > 31) {
    Serial.println(st.taps[0] == 0xFF || st.clk_tap == 0xFF
                     ? "CALW: the Au's bitstream has no input/CLK delay opcode"
                     : "CALW: no two status reads agreed (calibrate the reads first)");
    Serial.println("CALW END");
    return;
  }
  uint8_t old_taps[8];
  memcpy(old_taps, st.taps, 8);
  const uint32_t old_clk = st.clk_tap;
  static uint32_t bad_any[63];      // index s + 31
  static uint32_t bad_line[63][8];
  bool stopped = false;
  memset(txbuf, 0xff, sizeof(txbuf)); // the write padding stays 0xFF
  int32_t sk;
  for (sk = -31; sk <= 31; sk++) {
    if (Serial.available()) {
      while (Serial.available()) {
        Serial.read();
      }
      stopped = true;
      break;
    }
    uint32_t* bl = bad_line[sk + 31];
    uint32_t ba = 0, done = 0;
    memset(bl, 0, 8 * sizeof(uint32_t));
    bool ok = au_set_skew(sk) && read_status(st, true) && st.clk_tap == skew_clk(sk);
    for (int k = 0; ok && k < 8; k++) {
      ok = st.taps[k] == skew_data(sk);
    }
    if (!ok) {
      // the taps couldn't be set or checked: bad on every line
      ba = 9999;
      for (int k = 0; k < 8; k++) {
        bl[k] = (used >> k & 1) ? 9999 : 0;
      }
    }
    while (ok && done < total) {
      uint32_t seed;
      if (harvested) {
        const Harvested& h = harv[done / per_s];
        seed = xfer_seed_of(h.seed, h.i);
      }
      else {
        seed = xfer_seed((sk + 31) * per_s + done);
      }
      uint8_t m = cal_write(seed, n);
      done++;
      if (m) {
        ba++;
        for (int k = 0; k < 8; k++) {
          bl[k] += m >> k & 1;
        }
        // stop once every line in use has 10 bad writes
        bool all = true;
        for (int k = 0; k < 8; k++) {
          if ((used >> k & 1) && bl[k] < 10) {
            all = false;
          }
        }
        if (all) {
          break;
        }
      }
    }
    bad_any[sk + 31] = ba;
    String line = "CALW " + String(sk) + " " + String(ba) + " " + String(done);
    for (int k = 0; k < 8; k++) {
      line += " " + String(bl[k]);
    }
    Serial.println(line);
    digitalToggle(LED_GREEN);
  }
  const int32_t last = sk - 1; // the last s measured
  int32_t a, b;
  if (!stopped) {
    if (longest_clean(-31, last, [](int32_t k) { return bad_any[k + 31] != 0; }, a, b)) {
      Serial.println("CALW: all lines clean s" + String(a) + "..s" + String(b) + " (" + String(b - a + 1) + " values)");
    }
    else {
      Serial.println("CALW: no common clean s");
    }
  }
  // per line
  int32_t mid[8] = {};
  int bad_k = -1;
  String note;
  for (int k = 0; k < 8 && !stopped; k++) {
    if (!(used >> k & 1)) {
      continue;
    }
    if (!longest_clean(-31, last, [k](int32_t x) { return bad_line[x + 31][k] != 0; }, a, b)) {
      bad_k = k;
      break;
    }
    mid[k] = a + (b - a) / 2;
    Serial.println("CALW: IO" + String(k) + " clean s" + String(a) + "..s" + String(b) + " (" + String(b - a + 1) + " values), middle s" + String(mid[k]));
    if (a == -31 || b == 31) {
      note = ", a run reaches the end of the sweep: its real middle may lie beyond";
    }
  }
  if (stopped || bad_k >= 0) {
    for (int k = 0; k < 8; k++) {
      au_set_delay(old_taps[k], 1 << k);
    }
    au_set_delay(old_clk, 0, true);
    Serial.println(stopped ? String("CALW: stopped, taps set back") : "CALW: no clean s on IO" + String(bad_k) + ", taps set back");
  }
  else {
    // CLK tap = -(earliest middle), data tap = middle + CLK tap
    int32_t lo = 31;
    for (int k = 0; k < 8; k++) {
      if ((used >> k & 1) && mid[k] < lo) {
        lo = mid[k];
      }
    }
    uint32_t clk_tap = lo < 0 ? -lo : 0;
    uint32_t d[8];
    for (int k = 0; k < 8; k++) {
      int32_t v = (used >> k & 1) ? mid[k] + (int32_t)clk_tap : mid[0] + (int32_t)clk_tap;
      if (v > 31) {
        v = 31;
        note += ", a data tap was limited to 31";
      }
      d[k] = v;
    }
    au_set_delay(clk_tap, 0, true);
    for (int k = 0; k < 8; k++) {
      au_set_delay(d[k], 1 << k);
    }
    // the same as -i settings: j<c>, then one i<d>:<mask> per tap value
    String taps, opts = "j" + String(clk_tap);
    uint8_t seen = 0;
    for (int k = 0; k < 8; k++) {
      taps += " " + String(d[k]);
      if (seen >> k & 1) {
        continue;
      }
      uint8_t mask = 0;
      for (int j = k; j < 8; j++) {
        if (d[j] == d[k]) {
          mask |= 1 << j;
        }
      }
      seen |= mask;
      opts += ",i" + String(d[k]) + (mask == 0xFF ? String("") : ":" + String(mask, HEX));
    }
    Serial.println("CALW: set CLK tap " + String(clk_tap) + ", data taps" + taps + " (-i " + opts + ")" + note);
  }
  if (read_status(st, true)) {
    print_taps(st);
  }
  Serial.println("CALW END");
}

// OCTOSPIM port 1 pins as AF, very high speed. The datasheet's OCTOSPI timings
// assume the I/O compensation cell is on, so turn that on too (it needs CSI).
static void init_pins()
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  for (const OspiPin& p : ospi_pins) {
    GPIO_InitTypeDef g = {};
    g.Pin = p.pin;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = p.pull;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = p.af;
    HAL_GPIO_Init(p.port, &g);
  }

  __HAL_RCC_CSI_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  HAL_EnableCompensationCell();
  uint32_t t0 = millis();
  while (!(SYSCFG->CCCSR & SYSCFG_CCCSR_READY)) {
    if (millis() - t0 > 10) {
      Serial.println("I/O compensation cell not ready");
      break;
    }
  }
}

// Clock OCTOSPI1 from PLL2R = 2 x mhz and (re)start it with prescaler 2.
// PLL2: HSE 8 MHz (from the ST-LINK) / M 4 = 2 MHz reference, VCO = 2 MHz x N
// (kept at 400 MHz or more, well inside the wide VCO range), PLL2R = VCO / R.
static bool set_clk(uint32_t mhz, bool quiet)
{
  if (mhz < 2 || mhz > MAX_CLK_MHZ) {
    Serial.println("CLK must be 2.." + String(MAX_CLK_MHZ) + " MHz");
    return false;
  }
  uint32_t r = (200 + mhz - 1) / mhz; // smallest R with VCO = 2 * mhz * R >= 400 MHz
  uint32_t n = mhz * r;               // VCO = 2 MHz * N

  static bool begun = false;
  if (begun) {
    HAL_OSPI_Abort(&hospi);
    HAL_OSPI_DeInit(&hospi); // change the kernel clock only while OCTOSPI1 is off
    // DeInit alone is not enough: after failed reads at 100 MHz with the
    // delay block on, every later read (any rate, any y/k) returned all 0x00
    // until the Nucleo was reset. So reset OCTOSPI1 (with its delay block)
    // and the OCTOSPI I/O manager completely before setting them up again.
    DLYB_OCTOSPI1->CR = 0;
    __HAL_RCC_OSPI1_FORCE_RESET();
    __HAL_RCC_IOMNGR_FORCE_RESET();
    __HAL_RCC_OSPI1_RELEASE_RESET();
    __HAL_RCC_IOMNGR_RELEASE_RESET();
  }

  RCC_PeriphCLKInitTypeDef clk = {};
  clk.PeriphClockSelection = RCC_PERIPHCLK_OSPI;
  clk.OspiClockSelection = RCC_OSPICLKSOURCE_PLL2;
  clk.PLL2.PLL2M = 4;
  clk.PLL2.PLL2N = n;
  clk.PLL2.PLL2P = r; // P (SDMMC) and Q are not used; keep them at 2 x mhz too
  clk.PLL2.PLL2Q = r;
  clk.PLL2.PLL2R = r;
  clk.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_1; // 2..4 MHz reference
  clk.PLL2.PLL2VCOSEL = RCC_PLL2VCOWIDE;
  clk.PLL2.PLL2FRACN = 0;
  bool ok = HAL_RCCEx_PeriphCLKConfig(&clk) == HAL_OK;

  clk_mhz = mhz;
  ok = ospi_init() && ok;
  begun = true;
  if (!quiet) {
    print_settings();
  }
  return ok;
}

static bool ospi_init()
{
  __HAL_RCC_OCTOSPIM_CLK_ENABLE();
  __HAL_RCC_OSPI1_CLK_ENABLE();
  __HAL_RCC_MDMA_CLK_ENABLE(); // u2

  hospi.Instance = OCTOSPI1;
  hospi.Init.FifoThreshold = FIFO_THRESHOLD; // FTF level in bytes (FTHRES = FIFO_THRESHOLD - 1)
  hospi.Init.DualQuad = HAL_OSPI_DUALQUAD_DISABLE;
  hospi.Init.MemoryType = HAL_OSPI_MEMTYPE_MICRON;
  hospi.Init.DeviceSize = 32;
  hospi.Init.ChipSelectHighTime = 2;
  hospi.Init.FreeRunningClock = HAL_OSPI_FREERUNCLK_DISABLE;
  hospi.Init.ClockMode = HAL_OSPI_CLOCK_MODE_0; // CLK low while NCS is high
  hospi.Init.WrapSize = HAL_OSPI_WRAP_NOT_SUPPORTED;
  hospi.Init.ClockPrescaler = 2; // kernel clock / 2: 50% duty cycle
  hospi.Init.SampleShifting = HAL_OSPI_SAMPLE_SHIFTING_NONE; // required with DTR data
  hospi.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_ENABLE;   // outputs 1/4 cycle after each edge
  hospi.Init.ChipSelectBoundary = 0;
  hospi.Init.DelayBlockBypass = dly_setting ? HAL_OSPI_DELAY_BLOCK_USED : HAL_OSPI_DELAY_BLOCK_BYPASSED;
  hospi.Init.MaxTran = 0;
  hospi.Init.Refresh = 0;
  if (HAL_OSPI_Init(&hospi) != HAL_OK) {
    Serial.println("HAL_OSPI_Init failed");
    return false;
  }

  OSPIM_CfgTypeDef io = {};
  io.ClkPort = 1;
  io.NCSPort = 1;
  io.DQSPort = 1; // PB2; only used by commands with DQS on (q1)
  io.IOLowPort = HAL_OSPIM_IOPORT_1_LOW;
  io.IOHighPort = HAL_OSPIM_IOPORT_1_HIGH;
  io.Req2AckTime = 1;
  if (HAL_OSPIM_Config(&hospi, &io, OSPI_TIMEOUT_MS) != HAL_OK) {
    Serial.println("HAL_OSPIM_Config failed");
    return false;
  }
  return dlyb_init();
}

// Delay block on the sampling clock (or DQS), set by hand: tap dly_tap with
// unit delay dly_setting - 1. Each tap adds one unit delay line, so the delay
// is about dly_tap x (unit delay); in Nucleo_OSPI tap 1 at unit 127 was about
// 5 ns, so tap 12 can reach roughly 60 ns.
// Calibration (LL DelayBlock_Enable, with the free-running clock on) was
// tried first: at CLK 100 MHz it ended at "1 tap per period, unit 126", so
// the line could only just span one period of its input clock, apparently
// the 200 MHz kernel clock (5 ns), not CLK. Tap 1 at unit 126 is then about
// 5 ns, far more than the fraction of a ns IO2 needs, and reads timed out.
static bool dlyb_init()
{
  if (dly_setting == 0) {
    DelayBlock_Disable(DLYB_OCTOSPI1);
    return true;
  }
  DelayBlock_Configure(DLYB_OCTOSPI1, dly_tap, dly_setting - 1);
  return true;
}

// Send the command phases (instruction, address, dummy cycles) of one
// transaction; the data phase follows with HAL_OSPI_Transmit or
// HAL_OSPI_Receive. With nbytes = 0 there is no data phase and the
// transaction is complete when this returns. The address (PRBS opcodes only: the seed) is 32 bits,
// SDR on IO0 like the instruction.
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
                     bool has_addr, uint32_t addr)
{
  uint32_t dmode;
  switch (lines) {
  case 8:
    dmode = HAL_OSPI_DATA_8_LINES;
    break;
  case 4:
    dmode = HAL_OSPI_DATA_4_LINES;
    break;
  default:
    dmode = HAL_OSPI_DATA_1_LINE;
    break;
  }
  OSPI_RegularCmdTypeDef c = {};
  c.OperationType = HAL_OSPI_OPTYPE_COMMON_CFG;
  c.FlashId = HAL_OSPI_FLASH_ID_1;
  c.Instruction = op;
  c.InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE; // always: the opcode gives the data width
  c.InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS;
  c.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  if (has_addr) {
    c.Address = addr;
    c.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    c.AddressSize = HAL_OSPI_ADDRESS_32_BITS;
    c.AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE;
  }
  else {
    c.AddressMode = HAL_OSPI_ADDRESS_NONE;
  }
  c.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  c.DataMode = nbytes ? dmode : HAL_OSPI_DATA_NONE; // 0: no data phase (0xD0)
  c.NbData = nbytes;
  c.DataDtrMode = HAL_OSPI_DATA_DTR_ENABLE;
  c.DummyCycles = ndummy;
  c.DQSMode = dqs ? HAL_OSPI_DQS_ENABLE : HAL_OSPI_DQS_DISABLE;
  c.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
  ospi_fail.step = ""; // a new transaction: forget an earlier, already handled failure
  uint32_t t0 = millis();
  if (HAL_OSPI_Command(&hospi, &c, OSPI_TIMEOUT_MS) != HAL_OK) {
    note_fail("command", 0, nbytes, t0);
    return false;
  }
  return true;
}

// print the current CLK rate and bus settings
static void print_settings()
{
  PLL2_ClocksTypeDef pll2;
  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  uint32_t kernel = pll2.PLL2_R_Frequency;
  uint32_t div = (OCTOSPI1->DCR2 & OCTOSPI_DCR2_PRESCALER) + 1;
  Serial.println("CLK: requested " + String(clk_mhz) + " MHz, kernel clock " + String(kernel / 1e6, 3) + " MHz / " + String(div) + " = " + String(kernel / div / 1e6, 3) + " MHz");
  String dly = "bypassed";
  if (dly_setting) {
    dly = "y" + String(dly_setting) + " k" + String(dly_tap) + " (tap " + String(dly_tap) + ", unit " + String(dly_setting - 1) + ", not calibrated)";
  }
  Serial.println("Bus: " + String(lines) + " line(s) DTR, " + String(dummy) + " dummy cycles, DQS " + (use_dqs ? "on" : "off") + ", delay block " + dly + ", warmup " + String(warmup_bytes) + " bytes, write " + (echo_mode ? "echo" : "fox") + ", fill " + fill_names[fill_mode]
                 + (fill_mode >= FILL_MDMA ? String(" (") + burst_names[mdma_burst] + ", read request " + String(mdma_rd_req) + " bytes, write tail " + tail_names[mdma_tail_mode] + ")" : String("")));
  Serial.println("Loop: " + String(loop_len) + " bytes, seed " + String(loop_seed) + ", only " + String(loop_only) + ", dump " + (loop_dump ? "on" : "off") + ", mode " + mode_names[loop_mode]);
}

// check commands entered on serial port (see the top of this file);
// returns true when a 't' command asks for a transaction now
static bool poll_commands()
{
  static char line[32]; // hp<seed>:<i> needs up to 23
  static size_t len = 0;
  bool go = false;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line) - 1) {
        line[len++] = c;
      }
      continue;
    }
    line[len] = 0;
    uint32_t v = strtoul(line + 1, nullptr, 10);
    switch (line[0]) {
    case 'f':
      set_clk(v);
      break;
    case 'l':
      if (v == 1 || v == 4 || v == 8) {
        lines = v;
        print_settings();
      }
      else {
        Serial.println("bus width must be 1, 4 or 8");
      }
      break;
    case 'd':
      if (v <= 31) {
        dummy = v;
        print_settings();
      }
      else {
        Serial.println("dummy cycles must be 0..31");
      }
      break;
    case 'q':
      use_dqs = v != 0;
      print_settings();
      break;
    case 'k':
      if (v >= 1 && v <= 12) {
        dly_tap = v;
        set_clk(clk_mhz); // re-init with the new delay
      }
      else {
        Serial.println("delay block tap must be 1..12");
      }
      break;
    case 'y':
      if (v <= 128) {
        dly_setting = v;
        set_clk(clk_mhz); // re-init with the new delay
      }
      else {
        Serial.println("delay block setting must be 0..128");
      }
      break;
    case 'w':
      if (v <= 196 && v % 2 == 0) {
        warmup_bytes = v;
        print_settings();
      }
      else {
        Serial.println("warmup bytes must be even, 0..196");
      }
      break;
    case 'e':
      echo_mode = v != 0;
      print_settings();
      break;
    case 'u':
      if (v <= FILL_MDMA_QUIET) {
        fill_mode = v;
        print_settings();
      }
      else {
        Serial.println("fill mode must be 0 (HAL), 1 (32-bit), 2 (MDMA) or 3 (MDMA, quiet wait)");
      }
      break;
    case 'b':
      if (v <= 3) {
        mdma_burst = v;
        print_settings();
      }
      else {
        Serial.println("MDMA burst must be 0 (single), 1 (SRAM side), 2 (both sides) or 3 (8 beats on x32 reads)");
      }
      break;
    case 'a':
      if (v <= 2) {
        mdma_tail_mode = v;
        print_settings();
      }
      else {
        Serial.println("MDMA write tail must be 0 (chained byte step), 1 (16-bit accesses for even lengths) or 2 (CPU writes the head)");
      }
      break;
    case 'x':
      if (v == 16 || v == 32) {
        mdma_rd_req = v;
        print_settings();
      }
      else {
        Serial.println("MDMA read request must be 16 or 32 bytes");
      }
      break;
    case 'i':
      set_input_delay(line + 1, false);
      break;
    case 'j':
      set_input_delay(line + 1, true);
      break;
    case 't':
      go = true;
      break;
    case '?':
      print_settings();
      break;
    case 'n':
      if (v >= 2 && v <= 256 && v % 2 == 0) {
        loop_len = v;
        print_settings();
      }
      else {
        Serial.println("loop bytes must be even, 2..256");
      }
      break;
    case 'z':
      loop_seed = v;
      print_settings();
      break;
    case 'g': {
      // g<L> | g<before>:<after>[:<k>]
      const char* c1 = strchr(line + 1, ':');
      ctx_ko = false;
      if (!c1) {
        pat_ctx = v != 0;
        ctx_before = ctx_after = v;
      }
      else {
        pat_ctx = true;
        ctx_before = v;
        ctx_after = strtoul(c1 + 1, nullptr, 10);
        const char* c2 = strchr(c1 + 1, ':');
        if (c2) {
          ctx_ko = true;
          ctx_ko_at = strtol(c2 + 1, nullptr, 10);
          const char* c3 = strchr(c2 + 1, ':');
          ctx_ko_mask = c3 ? (uint8_t)strtoul(c3 + 1, nullptr, 16) : 0xFF;
        }
      }
      Serial.println("cp context: " + context_desc());
      break;
    }
    case 'h':
      harvest_cmd(line + 1);
      break;
    case 'o':
      loop_only = v;
      print_settings();
      break;
    case 'v':
      loop_dump = v != 0;
      print_settings();
      break;
    case 'm':
      if (v <= MODE_LOOP_PRBS) {
        loop_mode = v;
        print_settings();
      }
      else {
        Serial.println("mode must be 0 (loop), 1 (PRBS read), 2 (PRBS write) or 3 (loop, PRBS data)");
      }
      break;
    }
    if (line[0] != 0 && strchr("fldqkyw", line[0])) {
      need_warmup = true;
    }
    if (line[0] == 'r' || line[0] == 'c') {
      len = 0;
      // after the warmup flag above
      if (line[0] == 'r') {
        loop_run(v);
      }
      else if (line[1] == 'w') {
        const bool h = line[2] == 'h'; // cwh<n>: harvested PRBS writes
        calibrate_write(strtoul(line + (h ? 3 : 2), nullptr, 10), h);
      }
      else if (line[1] == 'p') {
        calibrate(strtoul(line + 2, nullptr, 10), CAL_PATTERN);
      }
      else if (line[1] == 'h') {
        calibrate(strtoul(line + 2, nullptr, 10), CAL_HARVEST);
      }
      else {
        calibrate(v, CAL_PRBS);
      }
      continue;
    }
    len = 0;
  }
  return go;
}

// wait for the DRQ line from the AU, or a 't' command;
// returns true if DRQ started the transaction
static bool wait_sdata()
{
  Serial.println("Waiting for AU data ready");
  digitalWrite(LED_YELLOW, HIGH);
  bool drq = true;
  while (digitalRead(PIN_AU_DRQ) == LOW) {
    if (poll_commands()) {
      drq = false;
      break;
    }
  }
  digitalWrite(LED_YELLOW, LOW);
  Serial.println(drq ? "AU data ready" : "Transaction without DRQ");
  return drq;
}

static void print_hex(uint8_t x)
{
  if (x < 16) {
    Serial.print('0');
  }
  Serial.print(x, HEX);
}

static void print_hex32(uint32_t x)
{
  for (int s = 24; s >= 0; s -= 8) {
    print_hex(x >> s);
  }
}
