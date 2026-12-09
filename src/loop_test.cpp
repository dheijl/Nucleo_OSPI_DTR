// The r<n> runs: loopback (m0, m3), PRBS read (m1) and PRBS write (m2)
// transfers, their error reports, and the END/FIFO/TIME summary lines.

#include "loop_test.h"
#include "ospi_host.h"
#include "au_ospi.h"
#include "test_data.h"
#include "console.h"

// 256 bytes + the write padding (2 bytes on 8 lines)
uint8_t txbuf[260];
uint8_t rxbuf[260];
uint8_t rxbuf2[260]; // loopback: second read after an error

uint32_t loop_only = 0; // o<n>: repeat transfer n, 0 = off
bool loop_dump = false;
uint32_t loop_mode = MODE_LOOP;
const char* const mode_names[] = { "loop", "PRBS read", "PRBS write", "loop with PRBS data" };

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

void report_xfer(uint32_t i)
{
  uint32_t sr_now = ospi::sr();
  Serial.print("ERR " + String(i) + " XFER: HAL error 0x" + String(ospi::hal_error(), HEX));
  if (ospi::last_failure().step[0]) {
    const uint32_t sr = ospi::last_failure().sr;
    Serial.print(" in " + String(ospi::last_failure().step) + " after " + String(ospi::last_failure().ms) + " ms, "
                 + String(ospi::last_failure().done) + "/" + String(ospi::last_failure().len) + " bytes, SR ");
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
  ospi::clear_failure();
  ospi::abort();
}

// One loopback transfer (m0): loop write, loop read, compare; on a mismatch
// a second read tells READ / WRITE / READ2 apart (see loop_run). Returns the
// error kind, nullptr if the transfer was good.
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
    ospi::abort();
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
const char* xfer_prbs_read(uint32_t i, uint32_t n, bool quiet)
{
  uint32_t seed = xfer_seed(i);
  prbs_fill(seed, txbuf, n); // expected
  memset(rxbuf, 0, n);
  if (!(ospi::command(prbs_read_op(), dummy, n, use_dqs, true, seed)
        && ospi::receive(rxbuf))) {
    if (quiet) {
      ospi::abort();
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
  if (!(ospi::command(prbs_write_op(), 0, n + write_pad(), false, true, seed)
        && ospi::transmit(txbuf))) {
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
      ospi::abort();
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
//                              ospi::Stats); counts all writes and
//                              reads of the run (status reads too)
//   TIME: write <n> ideal <ns> ns, excess min/avg/max <ns>/<ns>/<ns> ns; read ...
//                              with u1/u2/u3, before END: data phase timing of
//                              data phases of 32+ bytes (see PhaseTime)
//   END <done> <errors> <kind> <n> ... ms <ms>[ stopped]   (the mode's kinds, lower case)
void loop_run(uint32_t count)
{
  const uint32_t n = loop_len;
  const char* const* kinds = mode_kinds[loop_mode];
  Serial.println("LOOP: " + (count ? String(count) : String("until stopped,")) + " transfers of " + String(n) + " bytes, seed " + String(loop_seed) + (loop_only ? ", only transfer " + String(loop_only) : String("")) + ", " + String(ospi::cfg.lines) + " line(s), mode " + mode_names[loop_mode]);
  warmup();
  ospi::reset_stats();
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
  if (ospi::cfg.access != ospi::Access::Hal) {
    auto ns = [](int64_t cyc) { return String((int32_t)(cyc * 1000000000LL / (int64_t)SystemCoreClock)); };
    auto line = [&](const char* name, const ospi::PhaseTime& t) {
      if (t.count == 0) {
        return String(name) + " none";
      }
      return String(name) + " " + String(t.count) + " ideal " + ns(t.ideal) + " ns, excess min/avg/max "
        + ns(t.min) + "/" + ns(t.sum / t.count) + "/" + ns(t.max) + " ns";
    };
    Serial.println("TIME: " + line("write", ospi::stats().wr) + "; " + line("read", ospi::stats().rd));
  }
  if (ospi::cfg.access == ospi::Access::Cpu || ospi::cfg.access == ospi::Access::Mdma) {
    Serial.println("FIFO: write empty " + String(ospi::stats().fifo_empty_xfers) + " (" + String(ospi::stats().fifo_empty_events)
                   + "), read full " + String(ospi::stats().fifo_full_xfers) + " (" + String(ospi::stats().fifo_full_events) + ")");
  }
  String end = "END " + String(done) + " " + String(errors);
  for (int k = 0; kinds[k]; k++) {
    String name = kinds[k];
    name.toLowerCase();
    end += " " + name + " " + String(per_kind[k]);
  }
  Serial.println(end + " ms " + String(millis() - t0) + (stopped ? " stopped" : ""));
}
