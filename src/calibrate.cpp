// Calibration: the delay block for reads (c<n>, cp<n>, ch<n>) and the Au's
// input delay for writes (cw<n>, cwh<n>, i<n>, j<n>).

#include "calibrate.h"
#include "au_ospi.h"
#include "console.h"
#include "loop_test.h"
#include "ospi_host.h"
#include "test_data.h"

// Finds the longest run of k in [lo, hi] with bad(k) == 0 and returns its
// ends in a and b (the first one if there are several). False if none.
template <typename F>
static bool longest_clean(int32_t lo, int32_t hi, F bad, int32_t &a,
                          int32_t &b) {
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

// Calibrate the delay block for reads: for y1..y128 at the current k, up to
// per_y reads of run_cfg.len bytes (a y stops early after 10 bad
// transfers or a failed transfer), then set y to the middle of the longest
// run of y values without a bad transfer. Only reads depend on y.
//  - c<n>: PRBS reads (fresh data per read, tests nothing else).
//  - cp<n>: reads of the 12 buffers of pattern_fill (test_data.cpp), stored
//  once
//    per y and variant with a loop write (writes don't depend on y, so a
//    write error would show at every y). 256 bytes, meant for 8 lines.
//    Also counts the bad reads per IO line.
//  - ch<n>: the same with the harvested transfers (harvest_fill) as the
//    buffers, run_cfg.len bytes each, per_y reads of each of them per y.
// Any character received stops it (y is then left as it was). Output:
//   CAL: k<k>, y1..y128, <per_y> PRBS|pattern reads of <n> bytes per y, ...
//   CAL: k<k>, y1..y128, <per_y> reads of each of <h> harvested transfers ...
//   CALY <y> <bad> <done>[ <IO0> .. <IO7>]   per y (cp, ch: bad reads per line)
//   CAL: clean y<a>..y<b> (<w> values) at k<k>, set y<c>[, note]
//   CAL: no clean y at k<k>, y stays <y>  |  CAL: stopped, y stays <y>
//   CAL: no harvested transfers (h<seed>:<i>), y stays <y>
//   CAL: harvested transfers are replayed with loop reads, at most LOOP_MAX
//   bytes ... CAL END
// followed by the CLK:/Bus:/Loop: settings lines.
void calibrate(uint32_t per_y, CalSource src) {
  const bool pattern = src != CAL_PRBS; // stored buffers, loop reads
  if (per_y == 0) {
    per_y = src == CAL_HARVEST ? 100 : 1000;
  }
  const uint32_t n = src == CAL_PATTERN ? PAT_LEN : run_cfg.len;
  const uint32_t old_y = ospi::cfg.delay;
  if (src == CAL_HARVEST && harv_count == 0) {
    Serial.println("CAL: no harvested transfers (h<seed>:<i>), y stays " +
                   String(old_y));
    Serial.println("CAL END");
    return;
  }
  if (src == CAL_HARVEST && n > au::LOOP_MAX) {
    Serial.println(
        "CAL: harvested transfers are replayed with loop reads, at most " +
        String(au::LOOP_MAX) + " bytes (the Au's receive buffer), n is " +
        String(n) + ", y stays " + String(old_y));
    Serial.println("CAL END");
    return;
  }
  const String what =
      src == CAL_HARVEST
          ? " reads of each of " + String(harv_count) +
                " harvested transfers of "
          : String(pattern ? " pattern" : " PRBS") + " reads of ";
  Serial.println("CAL: k" + String(ospi::cfg.delay_tap) + ", y1..y128, " +
                 String(per_y) + what + String(n) + " bytes per y, " +
                 String(ospi::cfg.lines) + " line(s) " + data_mode_name() +
                 ", " + String(ospi::cfg.clk_mhz) + " MHz, DQS " +
                 (au::cfg.dqs ? "on" : "off"));
  if (src == CAL_PATTERN && ctx_cfg.on) {
    Serial.println("CAL: patterns: " + context_desc() + ", in " +
                   String(CTX_VARIANTS) + " random surroundings");
  }
  if (src == CAL_PATTERN && ospi::cfg.lines != 8) {
    Serial.println("CAL: note: the patterns are made for 8 lines");
  }
  static uint32_t bad[129];
  bool stopped = false;
  memset(txbuf, 0xff, sizeof(txbuf));
  uint32_t y;
  for (y = 1; y <= 128; y++) {
    if (stop_requested()) {
      stopped = true;
      break;
    }
    ospi::cfg.delay = y;
    set_clk(ospi::cfg.clk_mhz,
            true); // a full OCTOSPI reset, needed after failed reads
    au::request_warmup();
    au::warmup();
    uint32_t b = 0, j = 0;
    uint32_t per_line[8] = {};
    if (!pattern) {
      while (j < per_y) {
        const Kind kind = xfer_prbs_read(y * per_y + j, n, true);
        j++;
        if (kind != Kind::None) {
          b++;
          if (b >= 10 || kind == Kind::Xfer) {
            break;
          }
        }
      }
    } else {
      bool give_up = false;
      const uint32_t nvar = src == CAL_HARVEST ? harv_count
                            : ctx_cfg.on       ? CTX_VARIANTS
                                               : PAT_VARIANTS;
      for (uint32_t k = 0; k < nvar && !give_up; k++) {
        // txbuf[n..] stay 0xFF (write padding)
        if (src == CAL_HARVEST) {
          harvest_fill(k, txbuf, n);
        } else {
          pattern_fill(k, txbuf, run_cfg.seed);
        }
        if (!au::loop_write(txbuf, n)) {
          report_xfer(y);
          b++;
          break;
        }
        // cp: per_y reads per y over all buffers; ch: per_y of each
        const uint32_t reads =
            src == CAL_HARVEST ? per_y : (per_y + nvar - 1) / nvar;
        for (uint32_t r = 0; r < reads; r++) {
          j++;
          if (!au::loop_read(rxbuf, n)) {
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
  int32_t best_a, best_b;
  const bool clean = longest_clean(
      1, (int32_t)y - 1, [](int32_t k) { return bad[k] != 0; }, best_a, best_b);
  if (stopped || !clean) {
    ospi::cfg.delay = old_y;
    String why = stopped ? String("stopped")
                         : "no clean y at k" + String(ospi::cfg.delay_tap);
    Serial.println("CAL: " + why + ", y stays " + String(old_y));
  } else {
    const int32_t best_len = best_b - best_a + 1;
    ospi::cfg.delay = (best_a + best_b) / 2;
    String note;
    if (best_b == 128) {
      note = ", the run reaches y128: its real middle may be higher";
      if (ospi::cfg.delay_tap < 12) { // k12 is the highest
        note += ", try k" + String(ospi::cfg.delay_tap + 1);
      }
    } else if (best_a == 1) {
      note = ", the run starts at y1: its real middle may be lower";
    }
    Serial.println("CAL: clean y" + String(best_a) + "..y" + String(best_b) +
                   " (" + String(best_len) + " values) at k" +
                   String(ospi::cfg.delay_tap) + ", set y" +
                   String(ospi::cfg.delay) + note);
  }
  Serial.println("CAL END");
  set_clk(ospi::cfg.clk_mhz);
  au::request_warmup();
}

// Prints the input delay taps the Au reported in st (IO0..IO7 and CLK), or
// that its bitstream doesn't have them (0xFF).
static void print_taps(const au::AuStatus &st) {
  if (st.taps[0] == 0xFF) {
    Serial.println(
        "Au input delay: the Au's bitstream has no input delay opcode");
    return;
  }
  Serial.print("Au input delay taps IO0..IO7:");
  for (int k = 0; k < 8; k++) {
    Serial.print(' ');
    Serial.print(st.taps[k]);
  }
  Serial.print(", CLK: ");
  Serial.println(st.clk_tap == 0xFF ? String("none (older bitstream)")
                                    : String(st.clk_tap));
}

// Handles i<n>[:<hex mask>] (data lines) and j<n> (clk: the CLK input); arg
// is the text after the letter. Sets the tap, then prints the Au's taps.
// A mask of 0 or without hex digits ("i3:0", "i3:x") is refused: 0 means all
// lines to au::set_delay.
void set_input_delay(const char *arg, bool clk) {
  char *end;
  uint32_t tap = strtoul(arg, &end, 10);
  uint32_t mask = 0; // all lines
  bool mask_ok = true;
  if (!clk && *end == ':') {
    mask = strtoul(end + 1, nullptr, 16); // 0 if there are no hex digits
    mask_ok = mask >= 1 && mask <= 0xFF;
  }
  if (end == arg || tap > 31 || !mask_ok) {
    Serial.println(clk ? "CLK delay must be 0..31 (j<tap>)"
                       : "input delay must be 0..31, optional line mask 1..FF "
                         "(i<tap>[:<hex>])");
    return;
  }
  if (!au::set_delay(tap, mask, clk)) {
    Serial.println("input delay: transfer failed");
    return;
  }
  au::AuStatus st;
  if (au::read_status(st, true)) {
    print_taps(st);
  } else {
    Serial.println("input delay set, but no two status reads agreed");
  }
}

// The IO lines that bad bits (the Au's status byte 10, ORed over a write)
// were on: 8 lines bit n = IOn; 4 lines both nibbles on IO0..IO3; 1 line IO0
static uint8_t bad_lines(uint8_t bits) {
  if (ospi::cfg.lines == 8) {
    return bits;
  }
  if (ospi::cfg.lines == 4) {
    return (bits | bits >> 4) & 0x0F;
  }
  return bits ? 0x01 : 0;
}

// The IO lines in use as a mask (bit n = IOn) for the current bus width:
// all 8, IO0..IO3, or IO0 only.
static uint8_t active_lines() {
  return ospi::cfg.lines == 8 ? 0xFF : ospi::cfg.lines == 4 ? 0x0F : 0x01;
}

// One PRBS write (of the given seed) for the write calibration, then the
// Au's status (prbs_write_checked). Returns the IO lines with bad bits (0 =
// clean); a failed transfer, an unknown result or a wrong seed counts for
// all lines.
static uint8_t cal_write(uint32_t seed, uint32_t n) {
  au::AuStatus st;
  switch (prbs_write_checked(seed, n, st)) {
  case WriteCheck::Ok:
    return 0;
  case WriteCheck::Xfer:
    ospi::abort();
    return active_lines();
  case WriteCheck::Unknown:
  case WriteCheck::Seed:
    return active_lines();
  case WriteCheck::Bad:
    break;
  }
  const uint8_t m = bad_lines(st.bits);
  return m ? m : active_lines();
}

// Calibrate the Au's write sampling, per IO line: for skew s = -31..31 (see
// au::set_skew; all lines move together), up to per_s PRBS writes of
// run_cfg.len bytes, each followed by a status read that tells which lines had
// bad bits. Each line gets its own longest clean run of s and its middle;
// then the CLK tap goes to minus the earliest middle and each line's data
// tap to its middle plus the CLK tap (the line with the earliest middle gets
// data tap 0). An s stops early once every line in use has 10 bad writes.
// Any character received stops it (the taps are then set back).
// SDR data (s1/s2): only s >= 0; s < 0 is skipped (no CALW line, counted as
// bad). A CLK tap delays the Au's read data too, which the Nucleo doesn't
// follow without DQS, and at 140 MHz j31 also broke the Au's instruction
// sampling: the 0xD0 that should move on was lost, the Au stayed at j31 and
// every later s failed (autocal_20261211_165546), while writes at j0 i15
// were clean.
// harvested (cwh<n>): instead of per_s writes with new seeds, per_s writes
// of each harvested transfer (hp<seed>:<i> only: the Au can check PRBS data
// alone), in list order; the rest is the same. loop_test.py --wauto uses
// the per-line maps and sets the final taps itself.
// Output:
//   CALW: s-31..s31 (data tap - CLK tap), <per_s> PRBS writes ...
//         (cwh: ..., <per_s> writes of each of <h> harvested PRBS transfers
//         ...)
//   CALW <s> <bad> <done> <IO0> .. <IO7>   per s: bad writes (any line),
//                                          writes done, bad writes per line
//   CALW: all lines clean s<a>..s<b> (<w> values)    (or: no common clean s)
//   CALW: IO<k> clean s<a>..s<b> (<w> values), middle s<m>   per line in use
//   CALW: set CLK tap <c>, data taps <d0> .. <d7> (-i j<c>,i<d>:<mask>,...)[,
//   note] CALW: no clean s on IO<k>, taps set back  |  CALW: stopped, taps set
//   back CALW: note: setting the taps FAILED ...      only if a transfer failed
//   Au input delay taps ...   (or: CALW: note: no two status reads agreed ...)
//   CALW END
void calibrate_write(uint32_t per_s, bool harvested) {
  if (per_s == 0) {
    per_s = harvested ? 100 : 1000;
  }
  const uint32_t n = run_cfg.len;
  const uint8_t used = active_lines();
  if (harvested) {
    uint32_t loops = 0;
    for (uint32_t k = 0; k < harv_count; k++) {
      loops += !harv[k].prbs;
    }
    if (harv_count == 0 || loops) {
      Serial.println(
          harv_count == 0
              ? String("CALW: no harvested transfers (hp<seed>:<i>)")
              : "CALW: " + String(loops) +
                    " harvested transfers are loopback data (h<seed>:<i>): the "
                    "Au can only check PRBS writes (hp<seed>:<i>)");
      Serial.println("CALW END");
      return;
    }
  }
  const String what = harvested ? " writes of each of " + String(harv_count) +
                                      " harvested PRBS transfers of "
                                : String(" PRBS writes of ");
  const int32_t s_lo = ospi::cfg.sdr ? 0 : -31; // see above
  Serial.println("CALW: s-31..s31 (data tap - CLK tap), " + String(per_s) +
                 what + String(n) + " bytes per s, " + String(ospi::cfg.lines) +
                 " line(s) " + data_mode_name() + ", " +
                 String(ospi::cfg.clk_mhz) + " MHz, fill " +
                 fill_names[(uint32_t)ospi::cfg.access] + ", per line");
  if (s_lo > -31) {
    Serial.println("CALW: note: SDR data, only s" + String(s_lo) +
                   "..s31 (CLK tap 0)");
  }
  const uint32_t total = harvested ? per_s * harv_count : per_s; // writes per s
  au::warmup();
  au::AuStatus st = {};
  if (!au::read_status(st, true) || st.taps[0] > 31 || st.clk_tap > 31) {
    Serial.println(
        st.taps[0] == 0xFF || st.clk_tap == 0xFF
            ? "CALW: the Au's bitstream has no input/CLK delay opcode"
            : "CALW: no two status reads agreed (calibrate the reads first)");
    Serial.println("CALW END");
    return;
  }
  uint8_t old_taps[8];
  memcpy(old_taps, st.taps, 8);
  const uint32_t old_clk = st.clk_tap;
  static uint32_t bad_any[63]; // index s + 31
  static uint32_t bad_line[63][8];
  bool stopped = false;
  memset(txbuf, 0xff, sizeof(txbuf)); // the write padding stays 0xFF
  int32_t sk;
  for (sk = -31; sk <= 31; sk++) {
    if (stop_requested()) {
      stopped = true;
      break;
    }
    uint32_t *bl = bad_line[sk + 31];
    uint32_t ba = 0, done = 0;
    memset(bl, 0, 8 * sizeof(uint32_t));
    if (sk < s_lo) {
      // not measured: bad on every line, so no clean run includes it
      bad_any[sk + 31] = 9999;
      for (int k = 0; k < 8; k++) {
        bl[k] = 9999;
      }
      continue;
    }
    bool ok = au::set_skew(sk) && au::read_status(st, true) &&
              st.clk_tap == au::skew_clk(sk);
    for (int k = 0; ok && k < 8; k++) {
      ok = st.taps[k] == au::skew_data(sk);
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
        const Harvested &h = harv[done / per_s];
        seed = xfer_seed_of(h.seed, h.i);
      } else {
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
    if (longest_clean(
            -31, last, [](int32_t k) { return bad_any[k + 31] != 0; }, a, b)) {
      Serial.println("CALW: all lines clean s" + String(a) + "..s" + String(b) +
                     " (" + String(b - a + 1) + " values)");
    } else {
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
    if (!longest_clean(
            -31, last, [k](int32_t x) { return bad_line[x + 31][k] != 0; }, a,
            b)) {
      bad_k = k;
      break;
    }
    mid[k] = a + (b - a) / 2;
    Serial.println("CALW: IO" + String(k) + " clean s" + String(a) + "..s" +
                   String(b) + " (" + String(b - a + 1) + " values), middle s" +
                   String(mid[k]));
    if (a == s_lo || b == 31) {
      note = ", a run reaches the end of the sweep: its real middle may lie "
             "beyond";
    }
  }
  bool set_ok = true; // all taps are tried, also after a failure
  if (stopped || bad_k >= 0) {
    for (int k = 0; k < 8; k++) {
      set_ok = au::set_delay(old_taps[k], 1 << k) && set_ok;
    }
    set_ok = au::set_delay(old_clk, 0, true) && set_ok;
    Serial.println(stopped ? String("CALW: stopped, taps set back")
                           : "CALW: no clean s on IO" + String(bad_k) +
                                 ", taps set back");
  } else {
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
      int32_t v = (used >> k & 1) ? mid[k] + (int32_t)clk_tap
                                  : mid[0] + (int32_t)clk_tap;
      if (v > 31) {
        v = 31;
        note += ", a data tap was limited to 31";
      }
      d[k] = v;
    }
    set_ok = au::set_delay(clk_tap, 0, true);
    for (int k = 0; k < 8; k++) {
      set_ok = au::set_delay(d[k], 1 << k) && set_ok;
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
      opts += ",i" + String(d[k]) +
              (mask == 0xFF ? String("") : ":" + String(mask, HEX));
    }
    Serial.println("CALW: set CLK tap " + String(clk_tap) + ", data taps" +
                   taps + " (-i " + opts + ")" + note);
  }
  // "note": loop_test.py prints those without taking them for the result
  if (!set_ok) {
    Serial.println("CALW: note: setting the taps FAILED (transfer error), see "
                   "the taps the Au reports");
  }
  if (au::read_status(st, true)) {
    print_taps(st);
  } else {
    Serial.println(
        "CALW: note: no two status reads agreed, the taps are not verified");
  }
  Serial.println("CALW END");
}
