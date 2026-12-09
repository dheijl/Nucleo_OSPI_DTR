// OCTOSPI1 host side: pins, kernel clock, delay block, the command phase and
// the data phase (HAL, 32-bit CPU access or MDMA), with the FIFO stall
// counters and the data phase timing. Knows nothing about the Au's opcodes.

#include "ospi_host.h"
#include "console.h"
#include "stm32h7xx_ll_delayblock.h"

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

// DS13313 is rated for DTR up to 110 MHz without DQS and 100 MHz with it
// (Tables 77 and 78, 2.7..3.6 V, 20 pF). Higher is allowed for experiments,
// up to the SDR limit (Table 76).
constexpr uint32_t MAX_CLK_MHZ = 140;

constexpr uint32_t START_LINES = 1;
constexpr uint32_t START_DUMMY = 8; // = DUMMY in the Au's alchitry_top.sv

constexpr uint32_t OSPI_TIMEOUT_MS = 100;

OSPI_HandleTypeDef hospi;

OspiFail ospi_fail = { "", 0, 0, 0, 0 };

static void note_fail(const char* step, uint32_t done, uint32_t len, uint32_t t0)
{
  ospi_fail.ms = millis() - t0;
  ospi_fail.sr = hospi.Instance->SR;
  ospi_fail.step = step;
  ospi_fail.done = done;
  ospi_fail.len = len;
}

uint32_t clk_mhz = 0;
uint32_t lines = START_LINES;
uint32_t dummy = START_DUMMY;
bool use_dqs = false;      // q<n>
// Delay block (DLYB) on the sampling clock, or on DQS with q1. 0 = bypassed.
uint32_t dly_setting = 0; // y<n>: 0 = bypassed, else unit delay n-1
uint32_t dly_tap = 1;     // k<n>: tap (phase) 1..12

uint32_t fill_mode = FILL_HAL;
const char* const fill_names[] = { "HAL", "32-bit", "MDMA", "MDMA, quiet wait" };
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
uint32_t mdma_burst = 2;
const char* const burst_names[] = { "single", "burst SRAM", "burst SRAM+DR", "burst 8 SRAM+DR" };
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
uint32_t mdma_rd_req = 32;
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
uint32_t mdma_tail_mode = 2;
const char* const tail_names[] = { "chained", "16-bit", "CPU head" };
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
uint32_t fifo_empty_events, fifo_empty_xfers;
uint32_t fifo_full_events, fifo_full_xfers;
PhaseTime time_wr, time_rd;
void time_reset()
{
  time_wr = time_rd = { 0, 0, INT32_MAX, INT32_MIN, 0 };
}

static bool ospi_init();
static bool dlyb_init();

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
bool ospi_transmit(const uint8_t* data)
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
bool ospi_receive(uint8_t* data)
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

// OCTOSPIM port 1 pins as AF, very high speed. The datasheet's OCTOSPI timings
// assume the I/O compensation cell is on, so turn that on too (it needs CSI).
void init_pins()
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
bool set_clk(uint32_t mhz, bool quiet)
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
bool ospi_cmd(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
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
