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
//   f<MHz>   set CLK, e.g. "f50" (whole MHz, 2..ospi::MAX_CLK_MHZ)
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
//            (ospi::transmit / ospi::receive: CLK mostly runs continuously,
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
//            n % 4 + 16 bytes (default), see cfg.mdma_tail in ospi_host.cpp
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
#include "ospi_host.h"
#include "au_ospi.h"
#include "test_data.h"
#include "loop_test.h"
#include "calibrate.h"
#include "console.h"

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
// Weak pull-ups on NCS and the data lines keep them defined while nobody
// drives them (bus turnaround, Au not connected), as the core's pin map does.
static const ospi::Pin ospi_pins[] = {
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

const char* const fill_names[] = { "HAL", "32-bit", "MDMA", "MDMA, quiet wait" };
const char* const burst_names[] = { "single", "burst SRAM", "burst SRAM+DR", "burst 8 SRAM+DR" };
const char* const tail_names[] = { "chained", "16-bit", "CPU head" };

constexpr uint32_t PIN_AU_DRQ = PE14;

const char* tqbf =
"the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n\
the quick brown fox jumps over the lazy dog0123456789THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG\r\n";

// e<n>: write back what was read instead of the fox text
static bool echo_mode = false;

static void transaction();
static bool wait_sdata();
static bool poll_commands();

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
  ospi::reset_stats();
  if (!prbs_selftest()) {
    Serial.println("PRBS table self-test failed");
    digitalWrite(LED_RED, HIGH);
  }
  if (!ospi::init_pins(ospi_pins, sizeof(ospi_pins) / sizeof(ospi_pins[0]))) {
    Serial.println("I/O compensation cell not ready");
  }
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
    if (!(ospi::command(read_op(), dummy, warmup_bytes, use_dqs)
          && ospi::receive(rxbuf))) {
      ospi::abort();
    }
  }
  need_warmup = false;
  memset(txbuf, 0xff, sizeof(txbuf)); // also the write padding
  memcpy(txbuf, tqbf, count);
  memset(rxbuf, 0, sizeof(rxbuf));
  auto st = micros();
  bool ok = ospi::command(read_op(), dummy, count, use_dqs)
    && ospi::receive(rxbuf);
  if (ok && echo_mode) {
    memcpy(txbuf, rxbuf, count); // the padding after it stays 0xFF
  }
  ok = ok
    && ospi::command(write_op(), 0, count + write_pad(), false)
    && ospi::transmit(txbuf);
  auto et = micros();
  digitalToggle(LED_GREEN);
  if (!ok) {
    // 1 = timeout, 2 = transfer, 0x10 = invalid sequence (driver still busy)
    Serial.println("OCTOSPI transfer failed, HAL error 0x" + String(ospi::hal_error(), HEX));
    // Without this the driver stays busy after a timeout and refuses every
    // later transfer with error 0x10.
    ospi::abort();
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

// ospi::set_clk, printing what the firmware printed before ospi_host was a
// library: the range error, a failed HAL_OSPI_Init / HAL_OSPIM_Config, then
// (unless quiet, and not after a range error) the settings
bool set_clk(uint32_t mhz, bool quiet)
{
  ospi::Status s = ospi::set_clk(mhz);
  if (s == ospi::Status::BadClock) {
    Serial.println("CLK must be " + String(ospi::MIN_CLK_MHZ) + ".." + String(ospi::MAX_CLK_MHZ) + " MHz");
    return false;
  }
  if (s == ospi::Status::Init) {
    Serial.println("HAL_OSPI_Init failed");
  }
  else if (s == ospi::Status::IoManager) {
    Serial.println("HAL_OSPIM_Config failed");
  }
  if (!quiet) {
    print_settings();
  }
  return s == ospi::Status::Ok;
}

// print the current CLK rate and bus settings
void print_settings()
{
  uint32_t kernel = ospi::kernel_hz();
  uint32_t div = ospi::prescaler();
  Serial.println("CLK: requested " + String(ospi::cfg.clk_mhz) + " MHz, kernel clock " + String(kernel / 1e6, 3) + " MHz / " + String(div) + " = " + String(kernel / div / 1e6, 3) + " MHz");
  String dly = "bypassed";
  if (ospi::cfg.delay) {
    dly = "y" + String(ospi::cfg.delay) + " k" + String(ospi::cfg.delay_tap) + " (tap " + String(ospi::cfg.delay_tap) + ", unit " + String(ospi::cfg.delay - 1) + ", not calibrated)";
  }
  Serial.println("Bus: " + String(ospi::cfg.lines) + " line(s) DTR, " + String(dummy) + " dummy cycles, DQS " + (use_dqs ? "on" : "off") + ", delay block " + dly + ", warmup " + String(warmup_bytes) + " bytes, write " + (echo_mode ? "echo" : "fox") + ", fill " + fill_names[(uint32_t)ospi::cfg.access]
                 + (ospi::cfg.access >= ospi::Access::Mdma ? String(" (") + burst_names[ospi::cfg.mdma_burst] + ", read request " + String(ospi::cfg.mdma_rd_req) + " bytes, write tail " + tail_names[ospi::cfg.mdma_tail] + ")" : String("")));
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
        ospi::cfg.lines = v;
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
        ospi::cfg.delay_tap = v;
        set_clk(ospi::cfg.clk_mhz); // re-init with the new delay
      }
      else {
        Serial.println("delay block tap must be 1..12");
      }
      break;
    case 'y':
      if (v <= 128) {
        ospi::cfg.delay = v;
        set_clk(ospi::cfg.clk_mhz); // re-init with the new delay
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
      if (v <= (uint32_t)ospi::Access::MdmaQuiet) {
        ospi::cfg.access = (ospi::Access)v;
        print_settings();
      }
      else {
        Serial.println("fill mode must be 0 (HAL), 1 (32-bit), 2 (MDMA) or 3 (MDMA, quiet wait)");
      }
      break;
    case 'b':
      if (v <= 3) {
        ospi::cfg.mdma_burst = v;
        print_settings();
      }
      else {
        Serial.println("MDMA burst must be 0 (single), 1 (SRAM side), 2 (both sides) or 3 (8 beats on x32 reads)");
      }
      break;
    case 'a':
      if (v <= 2) {
        ospi::cfg.mdma_tail = v;
        print_settings();
      }
      else {
        Serial.println("MDMA write tail must be 0 (chained byte step), 1 (16-bit accesses for even lengths) or 2 (CPU writes the head)");
      }
      break;
    case 'x':
      if (v == 16 || v == 32) {
        ospi::cfg.mdma_rd_req = v;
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

void print_hex(uint8_t x)
{
  if (x < 16) {
    Serial.print('0');
  }
  Serial.print(x, HEX);
}

void print_hex32(uint32_t x)
{
  for (int s = 24; s >= 0; s -= 8) {
    print_hex(x >> s);
  }
}
