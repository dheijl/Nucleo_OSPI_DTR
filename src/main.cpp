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
//   t        do one transaction now, without waiting for DRQ (scope checks)
//   ?        print the current settings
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

// Transaction format: 8-bit SDR instruction on 1 line, no address, dummy
// cycles only before read data, DTR data on `lines` lines. The opcode gives
// the width (made-up opcodes, different from Nucleo_OSPI's SDR ones):
//                    1 line  4 lines  8 lines
// write (-> Au)       0x0E    0x3E     0x8E
// read  (Au ->)       0x0D    0x6D     0x8D  (see write_op/read_op)
constexpr uint32_t START_LINES = 1;
constexpr uint32_t START_DUMMY = 8; // = DUMMY in the Au's alchitry_top.sv

constexpr uint32_t OSPI_TIMEOUT_MS = 100;

static OSPI_HandleTypeDef hospi;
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

static uint8_t txbuf[256];
static uint8_t rxbuf[256];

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

static void init_pins();
static bool set_clk(uint32_t mhz);
static bool ospi_init();
static bool dlyb_init();
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs);
static void transaction();
static void print_settings();
static bool wait_sdata();
static bool poll_commands();
#ifdef DEBUG
static void print_hex(uint8_t x);
#endif

void setup()
{
  Serial.begin(115200);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(PIN_AU_DRQ, INPUT_PULLDOWN); // idle (waiting) when the Au is not connected
  Serial.println("Nucleo_OSPI_DTR: AU on OCTOSPI1, OCTOSPIM port 1, DTR data");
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
          && HAL_OSPI_Receive(&hospi, rxbuf, OSPI_TIMEOUT_MS) == HAL_OK)) {
      HAL_OSPI_Abort(&hospi);
    }
  }
  need_warmup = false;
  memset(txbuf, 0xff, sizeof(txbuf)); // also the write padding
  memcpy(txbuf, tqbf, count);
  memset(rxbuf, 0, sizeof(rxbuf));
  auto st = micros();
  bool ok = ospi_cmd(read_op(), dummy, count, use_dqs)
    && HAL_OSPI_Receive(&hospi, rxbuf, OSPI_TIMEOUT_MS) == HAL_OK;
  if (ok && echo_mode) {
    memcpy(txbuf, rxbuf, count); // the padding after it stays 0xFF
  }
  ok = ok
    && ospi_cmd(write_op(), 0, count + write_pad(), false)
    && HAL_OSPI_Transmit(&hospi, txbuf, OSPI_TIMEOUT_MS) == HAL_OK;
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
static bool set_clk(uint32_t mhz)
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
  print_settings();
  return ok;
}

static bool ospi_init()
{
  __HAL_RCC_OCTOSPIM_CLK_ENABLE();
  __HAL_RCC_OSPI1_CLK_ENABLE();

  hospi.Instance = OCTOSPI1;
  hospi.Init.FifoThreshold = 4;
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

// Send the command phases (instruction, dummy cycles) of one transaction; the
// data phase follows with HAL_OSPI_Transmit or HAL_OSPI_Receive.
static bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs)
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
  c.AddressMode = HAL_OSPI_ADDRESS_NONE;
  c.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  c.DataMode = dmode;
  c.NbData = nbytes;
  c.DataDtrMode = HAL_OSPI_DATA_DTR_ENABLE;
  c.DummyCycles = ndummy;
  c.DQSMode = dqs ? HAL_OSPI_DQS_ENABLE : HAL_OSPI_DQS_DISABLE;
  c.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
  return HAL_OSPI_Command(&hospi, &c, OSPI_TIMEOUT_MS) == HAL_OK;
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
  Serial.println("Bus: " + String(lines) + " line(s) DTR, " + String(dummy) + " dummy cycles, DQS " + (use_dqs ? "on" : "off") + ", delay block " + dly + ", warmup " + String(warmup_bytes) + " bytes, write " + (echo_mode ? "echo" : "fox"));
}

// check commands entered on serial port (see the top of this file);
// returns true when a 't' command asks for a transaction now
static bool poll_commands()
{
  static char line[16];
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
    case 't':
      go = true;
      break;
    case '?':
      print_settings();
      break;
    }
    if (line[0] != 0 && strchr("fldqkyw", line[0])) {
      need_warmup = true;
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

#ifdef DEBUG
static void print_hex(uint8_t x)
{
  if (x < 16) {
    Serial.print('0');
  }
  Serial.print(x, HEX);
}
#endif
