// The r<n> runs: loopback (m0, m3), PRBS read (m1) and PRBS write (m2)
// transfers, their error reports, and the END/FIFO/TIME summary lines.

#include "loop_test.h"
#include "console.h"
#include "fastmem.h"
#include "ospi_host.h"
#include "test_data.h"

// alignas(8): fast_zero uses 64-bit stores (STRD)
alignas(8) uint8_t txbuf[BUF_LEN];
alignas(8) uint8_t rxbuf[BUF_LEN];
alignas(8) uint8_t rxbuf2[BUF_LEN];

RunConfig run_cfg;
const char *const mode_names[] = {"loop", "PRBS read", "PRBS write",
                                  "loop with PRBS data"};

// the kinds' names in the ERR lines (index: Kind)
static const char *const kind_names[] = {"",     "READ",   "WRITE", "READ2",
                                         "SEED", "STATUS", "XFER"};

// Per-step CPU time of the r<n> transfers (DWT cycles, sums over the run;
// see the STEPS: line in loop_run). Also summed during the calibrations
// (they use the same functions), but only r<n> resets and prints them.
struct StepSums {
  uint64_t fill;  // test data: PRBS or loopback data (expected or to send)
  uint64_t clear; // fast_zero of the receive buffer (m1)
  uint64_t bus; // the au:: calls of the transfer itself (command + data phase)
  uint64_t check;  // comparing the received data
  uint64_t status; // m2: the Au's status read(s)
  uint64_t total;  // the whole iteration of loop_run
};
static StepSums steps;

// The DWT cycle counter (CPU cycles, enabled in setup), for the step times.
// Wraps after 2^32 cycles (7.8 s at 550 MHz); differences stay right below
// that.
static inline uint32_t cyc() { return DWT->CYCCNT; }

// The PRBS seed of transfer i with the current seed setting (z<n>); the
// same i and z always give the same seed, so a transfer can be repeated.
uint32_t xfer_seed(uint32_t i) { return xfer_seed_of(run_cfg.seed, i); }

// One error line:
//   ERR <i> <kind>: <bad> bytes wrong (<first>..<last>), byte <first> got xx
//   want yy, bits xx[, <shape>]
// bits: all bits that were wrong in any byte, ORed (8 lines: bit n = IOn).
static void loop_report(uint32_t i, Kind kind, const uint8_t *got,
                        const uint8_t *want, uint32_t n) {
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
  Serial.print("ERR " + String(i) + " " + kind_names[(int)kind] + ": " +
               String(bad) + " bytes wrong (" + String(first) + ".." +
               String(last) + "), byte " + String(first) + " got ");
  print_hex(got[first]);
  Serial.print(" want ");
  print_hex(want[first]);
  Serial.print(", bits ");
  print_hex(bits);
  if (bad > 1) {
    Serial.print(all_ff  ? ", all FF from there on"
                 : late  ? ", one byte late from there on"
                 : early ? ", one byte early from there on"
                         : "");
  }
  Serial.println();
}

// ERR <i> XFER: the OCTOSPI transfer failed: the HAL error, and where
// (ospi::last_failure); then aborts the transfer. i is the transfer number,
// but calibrate passes y.
void report_xfer(uint32_t i) {
  const uint32_t sr_now = ospi::sr();
  const ospi::Failure &f = ospi::last_failure();
  Serial.print("ERR " + String(i) + " XFER: HAL error 0x" +
               String(ospi::hal_error(), HEX));
  if (f.step[0]) {
    const uint32_t sr = f.sr;
    Serial.print(" in " + String(f.step) + " after " + String(f.ms) + " ms, " +
                 String(f.done) + "/" + String(f.len) + " bytes, SR ");
    print_hex32(sr);
    Serial.print(" (BUSY " + String((sr & OCTOSPI_SR_BUSY) ? 1 : 0) +
                 " FLEVEL " +
                 String((sr & OCTOSPI_SR_FLEVEL) >> OCTOSPI_SR_FLEVEL_Pos) +
                 " FTF " + String((sr & OCTOSPI_SR_FTF) ? 1 : 0) + " TCF " +
                 String((sr & OCTOSPI_SR_TCF) ? 1 : 0) + " TEF " +
                 String((sr & OCTOSPI_SR_TEF) ? 1 : 0) + "), now ");
    print_hex32(sr_now);
  } else {
    Serial.print(" (step unknown)");
  }
  Serial.println();
  ospi::clear_failure();
  ospi::abort();
}

// One loopback transfer (m0, m3): loop write, loop read, compare; on a
// mismatch a second read tells READ / WRITE / READ2 apart (see loop_run).
// If that second read fails as a transfer, the kind is READ2 too, with a
// NOTE: line after the ERR line.
static Kind xfer_loop(uint32_t i, uint32_t n) {
  uint32_t t = cyc();
  if (run_cfg.mode == MODE_LOOP_PRBS) {
    au::prbs_fill(xfer_seed(i), txbuf, n); // the bytes m2 would send
  } else {
    loop_data(run_cfg.seed, i, txbuf, n);
  }
  uint32_t t2 = cyc();
  steps.fill += t2 - t;
  // loop_read clears rxbuf itself: counted as bus time here
  const bool ok = au::loop_write(txbuf, n) && au::loop_read(rxbuf, n);
  t = cyc();
  steps.bus += t - t2;
  if (!ok) {
    report_xfer(i);
    return Kind::Xfer;
  }
  const bool same = fast_equal(rxbuf, txbuf, n);
  steps.check += cyc() - t;
  if (same) {
    return Kind::None;
  }
  bool ok2 = au::loop_read(rxbuf2, n);
  const uint32_t err2 =
      ospi::hal_error(); // before abort or a later command changes them
  const char *const step2 = ospi::last_failure().step;
  if (!ok2) {
    ospi::abort();
  }
  Kind kind;
  if (ok2 && memcmp(rxbuf2, txbuf, n) == 0) {
    kind = Kind::Read;
  } else if (ok2 && memcmp(rxbuf2, rxbuf, n) == 0) {
    kind = Kind::Write;
  } else {
    kind = Kind::Read2;
  }
  loop_report(i, kind, rxbuf, txbuf, n);
  if (!ok2) {
    Serial.println("NOTE: transfer " + String(i) +
                   ": the second read failed as a transfer (HAL error 0x" +
                   String(err2, HEX) + " in " + step2 +
                   "), so READ2 says nothing about its data");
  }
  if (run_cfg.dump) {
    print_bytes("GOT: ", rxbuf, n);
    print_bytes("WANT: ", txbuf, n);
    print_bytes("AGAIN: ", rxbuf2, n);
  }
  return kind;
}

// Prints the SEED: line after a SEED error: the seed that was sent and the
// one the Au reported, both in hex.
static void report_seed(uint32_t sent, uint32_t got) {
  Serial.print("SEED: sent ");
  print_hex32(sent);
  Serial.print(", the Au got ");
  print_hex32(got);
  Serial.println();
}

// One PRBS read (m1, and calibrate with quiet): the Au sends the PRBS of
// the transfer's seed, the Nucleo compares. On a mismatch (not quiet) a
// status read tells whether the Au got the right seed.
Kind xfer_prbs_read(uint32_t i, uint32_t n, bool quiet) {
  uint32_t seed = xfer_seed(i);
  // the expected data is generated while comparing (prbs_equal); txbuf
  // only gets it for an error report (fill stays 0 when all is well)
  uint32_t t2 = cyc();
  fast_zero(rxbuf, n);
  uint32_t t = cyc();
  steps.clear += t - t2;
  const bool ok = au::prbs_read(seed, rxbuf, n);
  t2 = cyc();
  steps.bus += t2 - t;
  if (!ok) {
    if (quiet) {
      ospi::abort();
    } else {
      report_xfer(i);
    }
    return Kind::Xfer;
  }
  const bool same = au::prbs_equal(seed, rxbuf, n);
  steps.check += cyc() - t2;
  if (same) {
    return Kind::None;
  }
  if (quiet) {
    return Kind::Read;
  }
  au::prbs_fill(seed, txbuf, n); // expected, for loop_report and the dump
  au::AuStatus st;
  bool st_ok = au::read_status(st, true);
  const Kind kind = st_ok && st.seed != seed ? Kind::Seed : Kind::Read;
  loop_report(i, kind, rxbuf, txbuf, n);
  if (kind == Kind::Seed) {
    report_seed(seed, st.seed);
  }
  if (run_cfg.dump) {
    print_bytes("GOT: ", rxbuf, n);
    print_bytes("WANT: ", txbuf, n);
  }
  return kind;
}

// Sends the PRBS of seed (n bytes, left in txbuf) and reads the Au's verdict
// into st; the results are described in loop_test.h. Prints nothing, and a
// failed write isn't aborted: that is up to the caller.
WriteCheck prbs_write_checked(uint32_t seed, uint32_t n, au::AuStatus &st) {
  uint32_t t = cyc();
  au::prbs_fill(seed, txbuf, n); // the padding after n stays 0xFF
  uint32_t t2 = cyc();
  steps.fill += t2 - t;
  const bool ok = au::prbs_write(seed, txbuf, n);
  t = cyc();
  steps.bus += t - t2;
  if (!ok) {
    return WriteCheck::Xfer;
  }
  const bool good = au::read_status(st, false) && st.seed == seed &&
                    st.cnt == n && st.bad == 0;
  steps.status += cyc() - t;
  if (good) {
    return WriteCheck::Ok;
  }
  // something looks wrong: only believe a status that reads the same twice
  if (!au::read_status(st, true)) {
    return WriteCheck::Unknown;
  }
  if (st.seed != seed) {
    return WriteCheck::Seed;
  }
  if (st.cnt == n && st.bad == 0) {
    return WriteCheck::Ok; // the first status read was wrong, the write was
                           // fine
  }
  return WriteCheck::Bad;
}

// One PRBS write (m2): the Nucleo sends the PRBS of the transfer's seed,
// the Au compares; then the Au's status says how it went.
static Kind xfer_prbs_write(uint32_t i, uint32_t n) {
  const uint32_t seed = xfer_seed(i);
  au::AuStatus st;
  switch (prbs_write_checked(seed, n, st)) {
  case WriteCheck::Ok:
    return Kind::None;
  case WriteCheck::Xfer:
    report_xfer(i);
    return Kind::Xfer;
  case WriteCheck::Unknown:
    Serial.println("ERR " + String(i) +
                   " STATUS: no two status reads agreed, write result unknown");
    return Kind::Status;
  case WriteCheck::Seed:
    Serial.println(
        "ERR " + String(i) +
        " SEED: the Au checked another seed (address phase or opcode wrong)");
    report_seed(seed, st.seed);
    return Kind::Seed;
  case WriteCheck::Bad:
    break;
  }
  Serial.print("ERR " + String(i) + " WRITE: " + String(st.bad) +
               " bytes wrong of " + String(st.cnt) + " checked (sent " +
               String(n) + ")");
  if (st.first != 0xFFFF) {
    Serial.print(", byte " + String(st.first) + " want ");
    print_hex(txbuf[st.first < n ? st.first : 0]);
  }
  Serial.print(", bits ");
  print_hex(st.bits);
  Serial.println();
  if (run_cfg.dump) {
    // what the Au stored (a loop read: may have read errors of its own)
    if (!au::loop_read(rxbuf2, n)) {
      ospi::abort();
    }
    print_bytes("GOT: ", rxbuf2, n);
    print_bytes("WANT: ", txbuf, n);
  }
  return Kind::Write;
}

// error kinds per mode, in the order END prints them (Kind::None ends a list)
static const Kind kinds_loop[] = {Kind::Read, Kind::Write, Kind::Read2,
                                  Kind::Xfer, Kind::None};
static const Kind kinds_prbs_read[] = {Kind::Read, Kind::Seed, Kind::Xfer,
                                       Kind::None};
static const Kind kinds_prbs_write[] = {Kind::Write, Kind::Seed, Kind::Status,
                                        Kind::Xfer, Kind::None};
static const Kind *const mode_kinds[] = {kinds_loop, kinds_prbs_read,
                                         kinds_prbs_write, kinds_loop};

// Prints the STEPS: line (see loop_run): the step times averaged over the
// done transfers, in ns. Prints nothing if done is 0.
static void print_steps(uint32_t done) {
  if (done == 0) {
    return;
  }
  auto ns = [&](uint64_t cyc) {
    return String((uint32_t)(cyc / done * 1000000000ULL / SystemCoreClock));
  };
  const ospi::Stats &s = ospi::stats();
  // the data phase calls' parts: pre + (ideal + excess) + post
  auto parts = [&](const ospi::PhaseTime &t) {
    return (uint64_t)(t.pre + t.post + t.sum + (int64_t)t.ideal * t.count);
  };
  const uint64_t inside = parts(s.wr) + parts(s.rd);
  const uint64_t other = steps.total - steps.fill - steps.clear - steps.bus -
                         steps.check - steps.status;
  String line = "STEPS: avg per transfer, ns: total " + ns(steps.total) +
                " = fill " + ns(steps.fill) + " + clear " + ns(steps.clear) +
                " + bus " + ns(steps.bus) + " + check " + ns(steps.check) +
                " + status " + ns(steps.status) + " + other " + ns(other);
  auto part = [&](const char *name, const ospi::PhaseTime &t) -> String {
    if (t.count == 0) {
      return String("");
    }
    return String("; ") + name + " pre " + ns(t.pre) + " phase " +
           ns(t.sum + (int64_t)t.ideal * t.count) + " post " + ns(t.post);
  };
  line += "; bus = command etc. " +
          ns(steps.bus > inside ? steps.bus - inside : 0) +
          part("write", s.wr) + part("read", s.rd);
  Serial.println(line);
}

// Prints the TIME:, LEFTOVER: and FIFO: lines (see loop_run) from
// ospi::stats(), each only if the access mode (u<n>) and the run have data.
static void print_stats() {
  const ospi::Stats &s = ospi::stats();
  if (ospi::cfg.access != ospi::Access::Hal) {
    auto ns = [](int64_t cyc) {
      return String((int32_t)(cyc * 1000000000LL / (int64_t)SystemCoreClock));
    };
    auto line = [&](const char *name, const ospi::PhaseTime &t) {
      if (t.count == 0) {
        return String(name) + " none";
      }
      return String(name) + " " + String(t.count) + " ideal " + ns(t.ideal) +
             " ns, excess min/avg/max " + ns(t.min) + "/" +
             ns(t.sum / t.count) + "/" + ns(t.max) + " ns";
    };
    Serial.println("TIME: " + line("write", s.wr) + "; " + line("read", s.rd));
  }
  if (s.leftover_reads) {
    Serial.println("LEFTOVER: " + String(s.leftover_reads) + " reads left " +
                   String(s.leftover_bytes) +
                   " bytes in the FIFO, flushed (ES0491 2.8.9)");
  }
  if (ospi::cfg.access == ospi::Access::Cpu ||
      ospi::cfg.access == ospi::Access::Mdma) {
    Serial.println("FIFO: write empty " + String(s.fifo_empty_xfers) + " (" +
                   String(s.fifo_empty_events) + "), read full " +
                   String(s.fifo_full_xfers) + " (" +
                   String(s.fifo_full_events) + ")");
  }
}

// Run `count` transfers of the mode set with m<n> (0 = until a character
// arrives). Output:
//   LOOP: <count> transfers of <n> bytes, seed <seed>, <lines> line(s), mode
//   <mode> ERR <i> <KIND>: ...  per bad transfer. Kinds:
//     m0 loop        READ   the first read was wrong, a second read was right
//                    WRITE  both reads returned the same wrong data: the Au
//                           stored it wrong, or a read error that repeats
//                           exactly with the same data (common on hardware:
//                           a hint, not proof)
//                    READ2  both reads wrong, differently (or the second one
//                           failed as a transfer: a NOTE: line says so)
//     m1 PRBS read   READ, SEED (see xfer_prbs_read)
//     m2 PRBS write  WRITE, SEED, STATUS (see xfer_prbs_write)
//     all            XFER   the OCTOSPI transfer itself failed (HAL error)
//   SEED: sent <hex>, the Au got <hex>   after a SEED error
//   GOT:/WANT:[/AGAIN:] <hex>   with v1, after each ERR line
//   PROG <done> <errors> <ms>  about once a second
//   FIFO: write empty <xfers> (<events>), read full <xfers> (<events>)
//                              with u1/u2, before END: data phases in which the
//                              FIFO was seen empty/full = CLK stalls (see
//                              ospi::Stats); counts all writes and
//                              reads of the run (status reads too)
//   LEFTOVER: <n> reads left <b> bytes in the FIFO, flushed (ES0491 2.8.9)
//                              before END, only if it happened (see
//                              ospi::receive)
//   TIME: write <n> ideal <ns> ns, excess min/avg/max <ns>/<ns>/<ns> ns; read
//   ...
//                              with u1/u2/u3, before END: data phase timing of
//                              data phases of 32+ bytes (see ospi::PhaseTime)
//   STEPS: avg per transfer, ns: total <t> = fill <f> + clear <c> + bus <b> +
//   check <k> + status <s> + other <o>;
//          bus = command etc. <c>; write pre <p> phase <x> post <q>; read pre
//          <p> phase <x> post <q>
//                              before END: where the CPU time of a transfer
//                              goes (DWT; steps per StepSums; pre/phase/post
//                              per ospi::PhaseTime, data phases of 32+ bytes,
//                              averaged over all transfers; "command etc." =
//                              the bus calls minus those; status reads are
//                              under status, not bus)
//   END <done> <errors> <kind> <n> ... ms <ms>[ stopped]   (the mode's kinds,
//   lower case)
// A loopback mode (m0, m3) with n<n> above au::LOOP_MAX doesn't run:
//   LOOP: refused: ...  and  END 0 0 <kind> 0 ... ms 0 refused
void loop_run(uint32_t count) {
  const uint32_t n = run_cfg.len;
  const Kind *const kinds = mode_kinds[run_cfg.mode];
  const bool loop = run_cfg.mode == MODE_LOOP || run_cfg.mode == MODE_LOOP_PRBS;
  if (loop && n > au::LOOP_MAX) {
    Serial.println("LOOP: refused: mode " + String(mode_names[run_cfg.mode]) +
                   " takes at most " + String(au::LOOP_MAX) +
                   " bytes (the Au's receive buffer), n is " + String(n) +
                   "; PRBS modes m1/m2 take up to " + String(MAX_LEN));
    String end = "END 0 0";
    for (int k = 0; kinds[k] != Kind::None; k++) {
      String name = kind_names[(int)kinds[k]];
      name.toLowerCase();
      end += " " + name + " 0";
    }
    Serial.println(end + " ms 0 refused");
    return;
  }
  Serial.println(
      "LOOP: " + (count ? String(count) : String("until stopped,")) +
      " transfers of " + String(n) + " bytes, seed " + String(run_cfg.seed) +
      (run_cfg.only ? ", only transfer " + String(run_cfg.only) : String("")) +
      ", " + String(ospi::cfg.lines) + " line(s) " + data_mode_name() +
      ", mode " + mode_names[run_cfg.mode]);
  au::warmup();
  ospi::reset_stats();
  steps = {};
  digitalWrite(LED_RED, LOW);
  uint32_t errors = 0;
  uint32_t per_kind[4] = {};
  uint32_t done = 0;
  bool stopped = false;
  uint32_t t0 = millis();
  uint32_t t_prog = t0;
  memset(txbuf, 0xff, sizeof(txbuf)); // the write padding stays 0xFF
  for (uint32_t i = 0; count == 0 || i < count; i++) {
    const uint32_t t_iter = cyc();
    const uint32_t x =
        run_cfg.only ? run_cfg.only : i; // the transfer whose data to use
    if (stop_requested()) {
      stopped = true;
      break;
    }
    Kind kind;
    switch (run_cfg.mode) {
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
    if (kind != Kind::None) {
      errors++;
      digitalWrite(LED_RED, HIGH);
      for (int k = 0; kinds[k] != Kind::None; k++) {
        if (kinds[k] == kind) {
          per_kind[k]++;
        }
      }
    }
    done = i + 1;
    uint32_t now = millis();
    if (now - t_prog >= 1000) {
      t_prog = now;
      digitalToggle(LED_GREEN);
      Serial.println("PROG " + String(done) + " " + String(errors) + " " +
                     String(now - t0));
    }
    steps.total += cyc() - t_iter;
  }
  print_stats();
  print_steps(done);
  String end = "END " + String(done) + " " + String(errors);
  for (int k = 0; kinds[k] != Kind::None; k++) {
    String name = kind_names[(int)kinds[k]];
    name.toLowerCase();
    end += " " + name + " " + String(per_kind[k]);
  }
  Serial.println(end + " ms " + String(millis() - t0) +
                 (stopped ? " stopped" : ""));
}
