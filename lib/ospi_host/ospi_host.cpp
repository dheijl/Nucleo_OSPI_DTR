// OCTOSPI1 host driver (ospi_host.h): pins, kernel clock, delay block, the
// command phase and the data phase (HAL, 32-bit CPU access or MDMA), with the
// FIFO stall counters and the data phase timing.
//
// The comments use the Nucleo_OSPI_DTR commands that select the settings,
// and quote measurements made with that firmware and the Au:
// u0..u3 = cfg.access Hal, Cpu, Mdma, MdmaQuiet; b<n> = cfg.mdma_burst,
// x<n> = cfg.mdma_rd_req, a<n> = cfg.mdma_tail; r<n> = its test runs, which
// reset and print stats() (the FIFO: and TIME: lines).

#include "ospi_host.h"
#include "stm32h7xx_hal.h"
#include "stm32h7xx_ll_delayblock.h"
#include <string.h>

namespace ospi {

Config cfg;

static OSPI_HandleTypeDef hospi;
static Failure fail = { "", 0, 0, 0, 0 };
static Stats stat;
// the dummy cycles of the last command (phase_ideal)
static uint32_t cmd_dummy = 0;

// Records where a transfer failed, for last_failure(): the step, done of len
// bytes, SR now and the ms since t0 (HAL tick at the start of the step).
static void note_fail(const char* step, uint32_t done, uint32_t len, uint32_t t0)
{
  fail.ms = HAL_GetTick() - t0;
  fail.sr = hospi.Instance->SR;
  fail.step = step;
  fail.done = done;
  fail.len = len;
}

// u2: data phases shorter than this use the u1 code: they fit in the
// 32-byte FIFO (a read cannot stall CLK, a write is over before a stall
// matters), so setting up the MDMA would only cost time
static constexpr uint32_t MDMA_MIN_LEN = 32;
// u2 moves the data through this buffer (cache maintenance on whole 32-byte
// lines of a buffer of its own: the caller's buffer may share cache lines
// with other variables, which an invalidate would destroy). Longer data
// phases fall back to u1. 4 KB of data plus room for a write's padding
// (4096 + 2 bytes; a whole number of cache lines).
static constexpr uint32_t MDMA_BUF_LEN = 4096 + 32;
alignas(32) static uint8_t mdma_buf[MDMA_BUF_LEN];

// Copies into / out of mdma_buf, 16 bytes per loop: newlib-nano's memcpy
// (the STM32duino default, size-optimised) copies a byte at a time, 26 us
// for 4 KB at 550 MHz (STEPS: pre / post, 2026-12-09). The other side may
// be unaligned (a2 writes start at data + n % 4 + 16): the Cortex-M7 does
// unaligned word loads/stores on normal memory, the 4-byte memcpy compiles
// to one. no-tree-loop-distribute-patterns: else GCC may turn the loop
// back into a memcpy call.
#define NO_LIBCALL __attribute__((optimize("no-tree-loop-distribute-patterns")))
// Both sides 8-byte aligned (mdma_buf always is, the test buffers are
// alignas(8)): 32 bytes per loop in 64-bit accesses (LDRD/STRD or VLDR/VSTR
// on the M7's 64-bit AXI bus), which fault when unaligned, hence the check.
// a2 writes copy from src = data + n % 4 + 16, OFF = 1..3 bytes past a word
// boundary (8 lines DTR, 2 padding bytes: OFF 2; SDR, 1 padding byte: OFF 1
// or 3), into the aligned mdma_buf. A byte head can't align both sides (their
// offsets differ), so shift-merge from aligned word loads: each output word
// the top 4 - OFF bytes of one word and the low OFF bytes of the next. The
// unaligned word loads of the word loop cost ~5 us per 4 KB more than aligned
// ones (write pre 11.8 vs 6.9 us, 2026-12-13). The first and last load read
// up to 3 bytes outside src[0..n), but inside an aligned word that holds
// bytes of it: same memory, no fault. Other cases: the word loop.
// (Unaligned word loads paired into 64-bit stores weren't worth it.)
// Copies 16 bytes per loop while k + 16 <= n, returns the new k.
template <uint32_t OFF>
NO_LIBCALL static inline uint32_t copy_merge(uint8_t* dst, const uint8_t* src, uint32_t n)
{
  constexpr uint32_t R = 8 * OFF, L = 32 - R; // little-endian
  uint64_t* d = (uint64_t*)__builtin_assume_aligned(dst, 8);
  const uint32_t* s = (const uint32_t*)__builtin_assume_aligned(src - OFF, 4);
  uint32_t k = 0;
  uint32_t w0 = s[0];
  for (; k + 16 <= n; k += 16, d += 2, s += 4) {
    const uint32_t w1 = s[1], w2 = s[2], w3 = s[3], w4 = s[4];
    const uint32_t o0 = (w0 >> R) | (w1 << L);
    const uint32_t o1 = (w1 >> R) | (w2 << L);
    const uint32_t o2 = (w2 >> R) | (w3 << L);
    const uint32_t o3 = (w3 >> R) | (w4 << L);
    d[0] = o0 | (uint64_t)o1 << 32;
    d[1] = o2 | (uint64_t)o3 << 32;
    w0 = w4;
  }
  return k;
}

NO_LIBCALL static void copy_fast(uint8_t* dst, const uint8_t* src, uint32_t n)
{
  uint32_t k = 0;
  if ((((uintptr_t)dst | (uintptr_t)src) & 7U) == 0) {
    uint64_t* d = (uint64_t*)__builtin_assume_aligned(dst, 8);
    const uint64_t* s = (const uint64_t*)__builtin_assume_aligned(src, 8);
    for (; k + 32 <= n; k += 32, d += 4, s += 4) {
      const uint64_t a = s[0], b = s[1], c = s[2], e = s[3];
      d[0] = a;
      d[1] = b;
      d[2] = c;
      d[3] = e;
    }
  } else if (((uintptr_t)dst & 7U) == 0 && n >= 16) {
    switch ((uintptr_t)src & 3U) {
    case 1:
      k = copy_merge<1>(dst, src, n);
      break;
    case 2:
      k = copy_merge<2>(dst, src, n);
      break;
    case 3:
      k = copy_merge<3>(dst, src, n);
      break;
    default: // 4 past an 8-byte boundary: word-aligned, the word loop
      break;
    }
  }
  for (; k + 16 <= n; k += 16) {
    uint32_t a, b, c, d;
    memcpy(&a, src + k, 4);
    memcpy(&b, src + k + 4, 4);
    memcpy(&c, src + k + 8, 4);
    memcpy(&d, src + k + 12, 4);
    memcpy(dst + k, &a, 4);
    memcpy(dst + k + 4, &b, 4);
    memcpy(dst + k + 8, &c, 4);
    memcpy(dst + k + 12, &d, 4);
  }
  for (; k + 4 <= n; k += 4) {
    uint32_t a;
    memcpy(&a, src + k, 4);
    memcpy(dst + k, &a, 4);
  }
  for (; k < n; k++) {
    dst[k] = src[k];
  }
}
static MDMA_Channel_TypeDef* const MDMA_CH = MDMA_Channel0;
// cfg.mdma_burst (b<n> in Nucleo_OSPI_DTR): MDMA accesses per 16-byte
// request: b0 = 4 single 32-bit accesses on both sides, b1 = one 4-beat
// burst on the SRAM side, b2 = 4-beat bursts on both sides, also on the
// fixed DR address (default). Measured
// 2026-12-09 (DWT timing, 90 MHz, 254 bytes): b0 stalls CLK on writes and
// falls behind on reads (the DR accesses are the slow part; b1 doesn't
// help), b2 cuts ~450 ns per data phase and keeps up at 90 MHz; data
// correct with the fixed-address bursts.
// b3 = 8-beat bursts on both sides where the request moves 32 bytes (reads
// with x32), elsewhere as b2.
// cfg.mdma_rd_req (x<n>): bytes the MDMA moves per read request (TLEN + 1):
// x16 = the FIFO threshold, x32 (default) = two thresholds' worth per
// request, halving the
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
// cfg.mdma_tail (a<n>): how an MDMA write (Mdma / MdmaQuiet) handles a
// length that isn't a multiple of 4 (the 258-byte loop writes: 256 + 2
// bytes padding on l8):
// a0 = 32-bit accesses for n & ~3 bytes, then a chained second MDMA step
// (mdma_tail_node) writes the last 1..3 bytes one at a time. At 90 MHz the
// FIFO ran empty before those in ~30 % of the writes: during the block the
// FIFO level hovers just above the threshold (each request refills just in
// time), so there is no slack left for loading the linked list item and a
// new request.
// a1 = for even lengths the whole write in one block of 16-bit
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

// Clears the FIFO stall counters, the data phase timing and the leftover
// counters; min / max start at the extremes so the first value sets both.
void reset_stats()
{
  stat.fifo_empty_events = stat.fifo_empty_xfers = 0;
  stat.fifo_full_events = stat.fifo_full_xfers = 0;
  stat.wr = stat.rd = { 0, 0, INT32_MAX, INT32_MIN, 0, 0, 0 };
  stat.leftover_reads = stat.leftover_bytes = 0;
}

// The FIFO stall counters and data phase timing since the last
// reset_stats(). A reference: it keeps changing with later transfers.
const Stats& stats() { return stat; }

// Where and how the last transfer failed; step is "" if it didn't.
// A reference: the next command() clears the step.
const Failure& last_failure() { return fail; }

// Forgets the last failure: empties its step, which is what marks it as
// valid. The other fields keep their old values.
void clear_failure() { fail.step = ""; }

// Aborts the current transaction (HAL_OSPI_Abort) after a failed transfer,
// so the HAL accepts the next one.
// False if it didn't stop: then only set_clk() can help.
bool abort()
{
  if (hospi.State == HAL_OSPI_STATE_READY) {
    return true; // nothing to abort (HAL_OSPI_Abort would return an error)
  }
  // After a timeout inside the HAL (Access::Hal, or command()) the state is
  // ERROR, in which HAL_OSPI_Abort refuses to do anything. Pretend that a
  // command is pending, so that it does stop the OCTOSPI.
  if (hospi.State == HAL_OSPI_STATE_ERROR) {
    hospi.State = HAL_OSPI_STATE_CMD_CFG;
  }
  if (HAL_OSPI_Abort(&hospi) != HAL_OK) {
    return false;
  }
  // HAL_OSPI_Abort leaves the flags alone if the OCTOSPI wasn't busy any
  // more; an old TCF would end the next transfer's wait too early
  hospi.Instance->FCR = OCTOSPI_FCR_CTCF | OCTOSPI_FCR_CTEF;
  return true;
}

// The HAL's error code of the last transfer (HAL_OSPI_ERROR_*; the values
// are listed in ospi_host.h).
uint32_t hal_error() { return HAL_OSPI_GetError(&hospi); }

// The OCTOSPI's status register as it is now (BUSY, FLEVEL, FTF, TCF, TEF),
// for diagnostics.
uint32_t sr() { return hospi.Instance->SR; }

// The OCTOSPI kernel clock in Hz: the PLL2R frequency that the HAL computes
// from the actual PLL2 registers.
uint32_t kernel_hz()
{
  PLL2_ClocksTypeDef pll2;
  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  return pll2.PLL2_R_Frequency;
}

// The prescaler in use, read back from DCR2 (the register holds it minus
// one). CLK = kernel_hz() / prescaler().
uint32_t prescaler()
{
  return (OCTOSPI1->DCR2 & OCTOSPI_DCR2_PRESCALER) + 1;
}

static Status ospi_init();
static void dlyb_init();

// Data phase of a write command (after command): sends the command's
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
bool transmit(const uint8_t* data)
{
  if (cfg.access == Access::Hal) {
    uint32_t t0 = HAL_GetTick();
    if (HAL_OSPI_Transmit(&hospi, const_cast<uint8_t*>(data), TIMEOUT_MS) != HAL_OK) {
      note_fail("write (HAL_OSPI_Transmit)", 0, hospi.Instance->DLR + 1, t0);
      return false;
    }
    return true;
  }
  uint32_t n = hospi.Instance->DLR + 1;
  if (cfg.access >= Access::Mdma && n >= MDMA_MIN_LEN && n <= MDMA_BUF_LEN) {
    return ospi_transmit_mdma(data, n);
  }
  return ospi_transmit_cpu(data);
}

static uint32_t phase_ideal(uint32_t n, bool write);
static void phase_record(PhaseTime& t, uint32_t entry, uint32_t start, uint32_t end, uint32_t ideal);
static void phase_post(PhaseTime& t, uint32_t end);

// u1 data phase of a write (see transmit): the CPU fills the FIFO in
// 16-byte chunks. False on a timeout or when no command was sent first.
// u1 also records the TIME: data phase timing (PhaseTime), for data phases
// of MDMA_MIN_LEN bytes and more, as u2/u3 do, so the three can be compared
// (start just before the first DR write / the AR or IR write, end at TCF)
static bool ospi_transmit_cpu(const uint8_t* data)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("write: state not CMD_CFG", 0, 0, HAL_GetTick());
    return false;
  }
  const uint32_t entry = DWT->CYCCNT;
  OCTOSPI_TypeDef* o = hospi.Instance;
  uint32_t n = o->DLR + 1;
  const uint32_t ideal = phase_ideal(n, true);
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, 0U); // FMODE 00 = indirect write
  uint32_t t0 = HAL_GetTick();
  uint32_t k = 0;
  bool empty_seen = false;
  const uint32_t start = DWT->CYCCNT;
  while (k < n) {
    uint32_t sr = o->SR;
    if (!(sr & OCTOSPI_SR_FTF)) {
      if (HAL_GetTick() - t0 > TIMEOUT_MS) {
        note_fail("write: FIFO wait", k, n, t0);
        hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
        return false;
      }
      continue;
    }
    if (k > 0 && (sr & OCTOSPI_SR_FLEVEL) == 0) { // k 0: not started yet
      stat.fifo_empty_events++;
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
  stat.fifo_empty_xfers += empty_seen;
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (HAL_GetTick() - t0 > TIMEOUT_MS) {
      note_fail("write: TC wait", k, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      return false;
    }
  }
  const uint32_t end = DWT->CYCCNT;
  if (n >= MDMA_MIN_LEN) {
    phase_record(stat.wr, entry, start, end, ideal);
  }
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  if (n >= MDMA_MIN_LEN) {
    phase_post(stat.wr, end);
  }
  return true;
}

// Data phase of a read command (after command): receives the command's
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
static void flush_leftover();
bool receive(uint8_t* data)
{
  bool ok;
  if (cfg.access == Access::Hal) {
    uint32_t t0 = HAL_GetTick();
    ok = HAL_OSPI_Receive(&hospi, data, TIMEOUT_MS) == HAL_OK;
    if (!ok) {
      note_fail("read (HAL_OSPI_Receive)", 0, hospi.Instance->DLR + 1, t0);
    }
  }
  else {
    uint32_t n = hospi.Instance->DLR + 1;
    if (cfg.access >= Access::Mdma && n >= MDMA_MIN_LEN && n <= MDMA_BUF_LEN) {
      ok = ospi_receive_mdma(data, n);
    }
    else {
      ok = ospi_receive_cpu(data);
    }
  }
  if (ok) {
    flush_leftover();
  }
  return ok;
}

// ES0491 (STM32H72x/73x errata) 2.8.9: with DQS, a read whose data phase
// has fewer cycles than instruction + address + alternate + dummy together
// (here: 8 + 0/32 + dummy) may receive extra bytes. In indirect mode BUSY
// stays set while the FIFO isn't empty (RM0468 25.4.17), so such bytes
// would be the first ones the next read returns. Workaround (the errata's
// second one): abort after the data, which flushes the FIFO. Done only when
// something is left (FLEVEL > 0, or BUSY still set a moment after the
// data was read), and counted (stats leftover_*), so a run shows whether it
// happens at all. Cost otherwise: a few SR reads.
static void flush_leftover()
{
  OCTOSPI_TypeDef* o = hospi.Instance;
  uint32_t sr = o->SR;
  // BUSY may trail the last DR read by a few kernel clock cycles: give it
  // ~100 CPU cycles before calling it a leftover
  for (int k = 0; k < 10 && (sr & OCTOSPI_SR_BUSY) && !(sr & OCTOSPI_SR_FLEVEL); k++) {
    sr = o->SR;
  }
  if (!(sr & (OCTOSPI_SR_BUSY | OCTOSPI_SR_FLEVEL))) {
    return;
  }
  stat.leftover_reads++;
  stat.leftover_bytes += (sr & OCTOSPI_SR_FLEVEL) >> OCTOSPI_SR_FLEVEL_Pos;
  __DSB(); // RM0468 25.4.17: the current transactions finished before ABORT
  SET_BIT(o->CR, OCTOSPI_CR_ABORT);
  uint32_t t0 = HAL_GetTick();
  while ((o->SR & OCTOSPI_SR_BUSY) && HAL_GetTick() - t0 < 2) {
  }
  o->FCR = OCTOSPI_FCR_CTCF;
}

// u1 data phase of a read (see receive): the CPU empties the FIFO in 16-byte
// chunks, counts FIFO full events and records the timing as for writes.
// False on a timeout or when no command was sent first.
static bool ospi_receive_cpu(uint8_t* data)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("read: state not CMD_CFG", 0, 0, HAL_GetTick());
    return false;
  }
  const uint32_t entry = DWT->CYCCNT;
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
  uint32_t t0 = HAL_GetTick();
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
        stat.fifo_full_events++;
        full_seen = true;
      }
    }
    else if (left < FIFO_THRESHOLD && (sr & OCTOSPI_SR_TCF)) {
      chunk = left; // all received, the rest is in the FIFO (< 16 bytes: no stall)
    }
    else {
      if (HAL_GetTick() - t0 > TIMEOUT_MS) {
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
  stat.fifo_full_xfers += full_seen;
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (HAL_GetTick() - t0 > TIMEOUT_MS) {
      note_fail("read: TC wait", k, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      return false;
    }
  }
  const uint32_t end = tc_seen ? t_tc : DWT->CYCCNT;
  if (n >= MDMA_MIN_LEN) {
    phase_record(stat.rd, entry, start, end, ideal);
  }
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  if (n >= MDMA_MIN_LEN) {
    phase_post(stat.rd, end);
  }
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
// (cfg.mdma_tail). A read's last 0..3 bytes are read by the CPU after TC: the bus is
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

// Sets up the MDMA channel for one block of len bytes from src to dst, paced
// by the OCTOSPI's FIFO threshold request; to_dr: dst is DR (a write).
// enable false: set up only, mdma_enable starts it.
// clar: address of the next linked list item, 0 = none; req: bytes per
// request (buffer transfer, TLEN + 1), 16 or 32; size: access size, 2 = 32
// bits, 1 = 16 bits (a1 writes, see cfg.mdma_tail); len must be a multiple
// of it
// SUSPECT: req (cfg.mdma_rd_req on reads) isn't checked; with 0 the TLEN
// field (req - 1) underflows and overwrites the other CTCR fields.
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
  const uint32_t burst_bytes = cfg.mdma_burst >= 3 && req >= 32 ? 32 : 16;
  const uint32_t burst = __builtin_ctz(burst_bytes >> size);
  const uint32_t mem_burst = cfg.mdma_burst >= 1 ? burst : 0;
  const uint32_t dr_burst = cfg.mdma_burst >= 2 ? burst : 0;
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
  uint32_t t0 = HAL_GetTick();
  while ((MDMA_CH->CCR & MDMA_CCR_EN) && HAL_GetTick() - t0 < 2) {
  }
  CLEAR_BIT(hospi.Instance->CR, OCTOSPI_CR_DMAEN);
}

// Waits until the MDMA has moved its len bytes. Meanwhile counts FIFO
// stalls from SR: on a write FLEVEL 0 after the MDMA started and before
// its counter reaches 0, on a read FLEVEL 32; every change into that state is one event.
// *seen is set to true if there was one. u3 (sample false) doesn't read SR
// for that: only the MDMA's own registers.
// t_tc (reads): set to the DWT time when TCF is first seen (the last byte
// is off the bus), *tc_seen then true; read from SR in u2 and u3 (in u3
// only after the quiet wait).
static bool mdma_wait(bool write, uint32_t len, uint32_t t0, bool* seen, bool sample,
                      uint32_t* t_tc = nullptr, bool* tc_seen = nullptr)
{
  OCTOSPI_TypeDef* o = hospi.Instance;
  bool stalled = false; // the FIFO was empty (write) / full (read) at the last poll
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
    if (HAL_GetTick() - t0 > TIMEOUT_MS) {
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
    if (now && !stalled) {
      (write ? stat.fifo_empty_events : stat.fifo_full_events)++;
      *seen = true;
    }
    stalled = now;
  }
}

// Ideal duration in CPU cycles of a data phase of n bytes: instruction,
// dummy (reads) and data cycles at cfg.clk_mhz, no stalls (see PhaseTime).
static uint32_t phase_ideal(uint32_t n, bool write)
{
  uint32_t clk_cycles = 8 + (write ? 0 : cmd_dummy) + n * (cfg.sdr ? 8 : 4) / cfg.lines;
  return (uint32_t)((uint64_t)clk_cycles * SystemCoreClock / (cfg.clk_mhz * 1000000ULL));
}

// Adds one data phase to the timing in t: its excess over ideal (sum, min,
// max) and the time spent before its start.
// entry: DWT time when the data phase code was entered (PhaseTime::pre);
// end: DWT time when TCF was seen (the bus is done)
static void phase_record(PhaseTime& t, uint32_t entry, uint32_t start, uint32_t end, uint32_t ideal)
{
  int32_t ex = (int32_t)(end - start) - (int32_t)ideal;
  t.pre += start - entry;
  t.count++;
  t.sum += ex;
  t.min = ex < t.min ? ex : t.min;
  t.max = ex > t.max ? ex : t.max;
  t.ideal = ideal;
}

// Adds the time from end (TCF seen) to now to PhaseTime::post. Call it just
// before the return, so all work after the data phase is included.
static void phase_post(PhaseTime& t, uint32_t end)
{
  t.post += DWT->CYCCNT - end;
}

// u3: before polling anything, spin on the DWT cycle counter (inside the
// core, no bus access) for 90 % of the ideal data phase, so the polling
// can't get in the MDMA's way during that time.
// SUSPECT: no timeout. If the application didn't enable the DWT cycle
// counter, CYCCNT stands still and this never returns.
static void mdma_quiet_wait(uint32_t start, uint32_t ideal)
{
  if (cfg.access != Access::MdmaQuiet) {
    return;
  }
  uint32_t quiet = ideal / 10 * 9;
  while (DWT->CYCCNT - start < quiet) {
  }
}

// u2/u3 data phase of a write: copies data to mdma_buf, lets the MDMA feed
// the FIFO (n % 4 bytes as cfg.mdma_tail says) and waits for TCF.
// False on a timeout, an MDMA error or when no command was sent first.
static bool ospi_transmit_mdma(const uint8_t* data, uint32_t n)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("write: state not CMD_CFG", 0, 0, HAL_GetTick());
    return false;
  }
  const uint32_t entry = DWT->CYCCNT;
  OCTOSPI_TypeDef* o = hospi.Instance;
  const uint32_t r = n & 3U;
  // a1: an even length that isn't a multiple of 4 goes in 16-bit accesses,
  // all in one block
  const bool half = cfg.mdma_tail == 1 && r == 2;
  // a2: the CPU writes the first h = r + 16 bytes, the MDMA the rest (a
  // multiple of 4, ending with the last byte: no tail step)
  const uint32_t h = cfg.mdma_tail == 2 && r != 0 ? r + MDMA_HEAD_BYTES : 0;
  // the MDMA's first step: n - h bytes from data + h (a2), else from data
  const uint32_t m = h ? n - h : half ? n : n & ~3U;
  copy_fast(mdma_buf, data + h, n - h); // mdma_buf stays aligned for 32-bit accesses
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
  uint32_t t0 = HAL_GetTick();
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
  bool seen = false;
  // the stall counter's "moved < len" also holds in the second step (its
  // BNDT is 1..3), so an empty FIFO before the last bytes still counts
  bool ok = mdma_wait(true, m, t0, &seen, cfg.access == Access::Mdma);
  stat.fifo_empty_xfers += seen;
  if (!ok) {
    mdma_stop();
    return false;
  }
  while (!(o->SR & OCTOSPI_SR_TCF)) {
    if (HAL_GetTick() - t0 > TIMEOUT_MS) {
      note_fail("write: TC wait", n, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      mdma_stop();
      return false;
    }
  }
  const uint32_t end = DWT->CYCCNT;
  phase_record(stat.wr, entry, start, end, ideal);
  mdma_stop();
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  phase_post(stat.wr, end);
  return true;
}

// u2/u3 data phase of a read: the MDMA moves n & ~3 bytes to mdma_buf, the
// CPU reads the last 0..3 from DR and copies the buffer to data.
// False on a timeout, an MDMA error or when no command was sent first.
static bool ospi_receive_mdma(uint8_t* data, uint32_t n)
{
  if (hospi.State != HAL_OSPI_STATE_CMD_CFG) {
    note_fail("read: state not CMD_CFG", 0, 0, HAL_GetTick());
    return false;
  }
  const uint32_t entry = DWT->CYCCNT;
  OCTOSPI_TypeDef* o = hospi.Instance;
  const uint32_t m = n & ~3U; // the MDMA's part
  uint32_t ar = o->AR, ir = o->IR;
  MODIFY_REG(o->CR, OCTOSPI_CR_FMODE, OCTOSPI_CR_FMODE_0); // 01 = indirect read
  const uint32_t ideal = phase_ideal(n, false);
  mdma_start((uint32_t)&o->DR, (uint32_t)mdma_buf, m, false, 0, cfg.mdma_rd_req);
  SET_BIT(o->CR, OCTOSPI_CR_DMAEN);
  const uint32_t start = DWT->CYCCNT; // before the start (see ospi_transmit_mdma)
  if (o->CCR & OCTOSPI_CCR_ADMODE) {
    o->AR = ar; // starts the transfer
  }
  else {
    o->IR = ir;
  }
  uint32_t t0 = HAL_GetTick();
  mdma_quiet_wait(start, ideal);
  bool seen = false;
  // end of the read = TCF (the last byte off the bus), not the MDMA being
  // done: so the timing shows CLK stalls only, not the MDMA emptying the
  // FIFO after the bus has finished
  uint32_t t_tc = 0;
  bool tc_seen = false;
  bool ok = mdma_wait(false, m, t0, &seen, cfg.access == Access::Mdma, &t_tc, &tc_seen);
  stat.fifo_full_xfers += seen;
  while (ok && !(o->SR & OCTOSPI_SR_TCF)) {
    if (HAL_GetTick() - t0 > TIMEOUT_MS) {
      note_fail("read: TC wait", m, n, t0);
      hospi.ErrorCode = HAL_OSPI_ERROR_TIMEOUT;
      ok = false;
    }
  }
  const uint32_t end = tc_seen ? t_tc : DWT->CYCCNT;
  if (ok) {
    phase_record(stat.rd, entry, start, end, ideal);
  }
  mdma_stop(); // before the CPU reads the last bytes: FTF is still set for them
  if (!ok) {
    return false;
  }
  for (uint32_t k = m; k < n; k++) {
    data[k] = *(__IO uint8_t*)&o->DR;
  }
  SCB_InvalidateDCache_by_Addr((uint32_t*)mdma_buf, (m + 31) & ~31U);
  copy_fast(data, mdma_buf, m);
  o->FCR = OCTOSPI_FCR_CTCF;
  hospi.State = HAL_OSPI_STATE_READY;
  phase_post(stat.rd, end);
  return true;
}

// OCTOSPIM port 1 pins as AF, very high speed. The datasheet's OCTOSPI timings
// assume the I/O compensation cell is on, so turn that on too (it needs CSI).
bool init_pins(const Pin* pins, size_t n)
{
  for (size_t k = 0; k < n; k++) {
    const Pin& p = pins[k];
    // the port's clock (as __HAL_RCC_GPIOx_CLK_ENABLE: AHB4ENR bit = port
    // index, then a read back for the delay)
    SET_BIT(RCC->AHB4ENR, 1U << (((uint32_t)p.port - GPIOA_BASE) / (GPIOB_BASE - GPIOA_BASE)));
    (void)READ_BIT(RCC->AHB4ENR, RCC_AHB4ENR_GPIOAEN);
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
  uint32_t t0 = HAL_GetTick();
  while (!(SYSCFG->CCCSR & SYSCFG_CCCSR_READY)) {
    if (HAL_GetTick() - t0 > 10) {
      return false;
    }
  }
  return true;
}

// Clock OCTOSPI1 from PLL2R = 2 x mhz and (re)start it with prescaler 2.
// PLL2: HSE 8 MHz (from the ST-LINK) / M 4 = 2 MHz reference, VCO = 2 MHz x N
// (kept at 400 MHz or more, well inside the wide VCO range), PLL2R = VCO / R.
Status set_clk(uint32_t mhz)
{
  if (mhz < MIN_CLK_MHZ || mhz > MAX_CLK_MHZ) {
    return Status::BadClock;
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
  const bool clk_ok = HAL_RCCEx_PeriphCLKConfig(&clk) == HAL_OK;

  // also after a failed clock setup, so that the OCTOSPI registers are set up
  // and a later set_clk can try again; cfg.clk_mhz is the requested rate then.
  // The clock error is the one returned: an ospi_init error may follow from it.
  cfg.clk_mhz = mhz;
  Status s = ospi_init();
  begun = true;
  return clk_ok ? s : Status::ClockConfig;
}

// Enables the clocks and sets up OCTOSPI1, the I/O manager (port 1) and the
// delay block from cfg. Called by set_clk, with the kernel clock already set.
// Returns which HAL step failed, or Ok.
static Status ospi_init()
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
  // DTR data: no sample shift (required), DHQC on (outputs 1/4 cycle after
  // each edge). SDR data: DHQC off (DTR only), sample shift as cfg.sshift.
  hospi.Init.SampleShifting = cfg.sdr && cfg.sshift ? HAL_OSPI_SAMPLE_SHIFTING_HALFCYCLE
                                                    : HAL_OSPI_SAMPLE_SHIFTING_NONE;
  hospi.Init.DelayHoldQuarterCycle = cfg.sdr ? HAL_OSPI_DHQC_DISABLE : HAL_OSPI_DHQC_ENABLE;
  hospi.Init.ChipSelectBoundary = 0;
  hospi.Init.DelayBlockBypass = cfg.delay ? HAL_OSPI_DELAY_BLOCK_USED : HAL_OSPI_DELAY_BLOCK_BYPASSED;
  hospi.Init.MaxTran = 0;
  hospi.Init.Refresh = 0;
  if (HAL_OSPI_Init(&hospi) != HAL_OK) {
    return Status::Init;
  }

  OSPIM_CfgTypeDef io = {};
  io.ClkPort = 1;
  io.NCSPort = 1;
  io.DQSPort = 1; // PB2; only used by commands with DQS on (q1)
  io.IOLowPort = HAL_OSPIM_IOPORT_1_LOW;
  io.IOHighPort = HAL_OSPIM_IOPORT_1_HIGH;
  io.Req2AckTime = 1;
  if (HAL_OSPIM_Config(&hospi, &io, TIMEOUT_MS) != HAL_OK) {
    return Status::IoManager;
  }
  dlyb_init();
  return Status::Ok;
}

// Delay block on the sampling clock (or DQS), set by hand: tap cfg.delay_tap with
// unit delay cfg.delay - 1. Each tap adds one unit delay line, so the delay
// is about cfg.delay_tap x (unit delay); in Nucleo_OSPI tap 1 at unit 127 was about
// 5 ns, so tap 12 can reach roughly 60 ns.
// Calibration (LL DelayBlock_Enable, with the free-running clock on) was
// tried first: at CLK 100 MHz it ended at "1 tap per period, unit 126", so
// the line could only just span one period of its input clock, apparently
// the 200 MHz kernel clock (5 ns), not CLK. Tap 1 at unit 126 is then about
// 5 ns, far more than the fraction of a ns IO2 needs, and reads timed out.
static void dlyb_init()
{
  if (cfg.delay == 0) {
    DelayBlock_Disable(DLYB_OCTOSPI1);
    return;
  }
  DelayBlock_Configure(DLYB_OCTOSPI1, cfg.delay_tap, cfg.delay - 1);
}

// Send the command phases (instruction, address, dummy cycles) of one
// transaction; the data phase follows with HAL_OSPI_Transmit or
// HAL_OSPI_Receive. With nbytes = 0 there is no data phase and the
// transaction is complete when this returns. The address (PRBS opcodes only: the seed) is 32 bits,
// SDR on IO0 like the instruction.
bool command(uint8_t op, uint32_t ndummy, uint32_t nbytes, bool dqs,
                     bool has_addr, uint32_t addr)
{
  uint32_t dmode;
  switch (cfg.lines) {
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
  c.DataDtrMode = cfg.sdr ? HAL_OSPI_DATA_DTR_DISABLE : HAL_OSPI_DATA_DTR_ENABLE;
  c.DummyCycles = ndummy;
  cmd_dummy = ndummy;
  c.DQSMode = dqs ? HAL_OSPI_DQS_ENABLE : HAL_OSPI_DQS_DISABLE;
  c.SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD;
  fail.step = ""; // a new transaction: forget an earlier, already handled failure
  uint32_t t0 = HAL_GetTick();
  if (HAL_OSPI_Command(&hospi, &c, TIMEOUT_MS) != HAL_OK) {
    note_fail("command", 0, nbytes, t0);
    return false;
  }
  return true;
}

} // namespace ospi
