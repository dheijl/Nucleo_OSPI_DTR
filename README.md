# Nucleo_OSPI_DTR

NUCLEO-H723ZG (STM32H723ZG) as an **OCTOSPI controller in DTR mode** (data
on both CLK edges) for the Alchitry Au, with optional DQS. This is the DTR
follow-up to [Nucleo_OSPI](../Nucleo_OSPI), which runs octal SDR reliably at
100 MHz (100 MB/s; 110 MHz only with friendly data). The FPGA side is `nucleo_ospi_dtr` in AlchitryAuTests
(wiring, design and timing in its README).

The pins are the same as Nucleo_OSPI's, plus DQS on PB2. The pin sections
below are copied from there.

![NUCLEO-H723ZG wired to the Alchitry Au](docs/nucleo_ospi_dtr.jpg)

The test setup: the NUCLEO-H723ZG (left) wired to the Alchitry Au with a
Br breakout board on top (right), jumper wires for the signals and several
GND wires. "What this means in practice" at the end covers what wiring
like this does at 100+ MHz.

PlatformIO, `env:nucleo_h723zg`, STM32duino Arduino with direct `HAL_OSPI_*`
calls, `upload_protocol = stlink`. `Serial` is USART3, the ST-LINK virtual COM
port, at 115200 baud.

## Where it ended up (2026-12-11)

The rest of this README is in the order things were tried. The outcome,
firmware side (the link and calibration results are in the Au README,
"Where it ended up" and "Recommended settings per CLK rate"):

- **Use MDMA for the data phase: `u3,b2,x32,a2`.** Only MDMA keeps CLK
  running continuously, in both directions up to 90 MHz and over 4 KB
  transfers (~174 MB/s on the bus at 90 MHz). The HAL (`u0`, a byte per
  access) and 32-bit CPU access (`u1`) both let the FIFO run empty on
  writes or full on reads, and the OCTOSPI then stops CLK between data
  cycles ("FIFO access and clock stalls", "u2: MDMA"). What made MDMA
  fast enough:
  - `b2`: 4-beat bursts, also on the fixed `DR` address;
  - `x32`: 32-byte read requests at the 16-byte FIFO threshold (the
    per-request overhead stalled reads above 75 MHz with 16);
  - `a2`: on writes whose length isn't a multiple of 4 (the padding),
    the CPU writes the first n % 4 + 16 bytes, the MDMA the rest in 32-bit
    bursts;
  - `u3`: the CPU doesn't poll the OCTOSPI during the data phase (`u2`'s
    polling cost ~2 % stalls at 90 MHz).
- **Watch out for the stall counters and the timing:** the FIFO
  empty/full counters missed most stalls; only the DWT timing (`TIME:`,
  excess over the ideal bus time, and length tests: does the excess grow
  with the length?) shows a continuous clock.
- **The CPU work per transfer** is mostly the test itself (PRBS fill and
  compare, ~75 us per 4 KB at 80 MHz with `-O2` and table-driven PRBS),
  not the driver ("4096-byte transfers", "Making the CPU work faster").
  Zero-copy MDMA on the caller's buffer was tried and dropped
  (2026-12-10): reads gained nothing (cache misses moved to the
  compare), and the 16-bit packed source that writes need with the 2-byte
  padding stalled CLK.
- **STM32H72x errata** ("DQS errata"): DQS only on 8 lines (2.8.8: `l1 q1`
  reads are corrupted, the firmware warns); possible extra bytes after
  short DQS reads (2.8.9: `ospi::receive` flushes them and counts them in
  `LEFTOVER:`, never seen so far); odd addresses and byte counts (2.8.4:
  the firmware uses even seeds and lengths).
- **Code layout** ("Firmware"): `lib/ospi_host` is the OCTOSPI driver
  (HAL and CMSIS only, no Arduino, no printing: clock, delay block,
  command and data phases, MDMA, stats), `lib/au_ospi` the Au's protocol
  (opcodes, padding, loop/PRBS/status, input delays), `src/` the test
  driver (serial commands, loop tests, calibrations). `loop_test.py` and
  `autocal.py` in the Au project drive it.
- **SDR data too** (2026-12-11, `s<n>`): `s1` SDR, `s2` SDR with the
  sample shift (`ospi::Config::sdr` / `sshift`, applied in `set_clk`:
  DHQC off, `SSHIFT`; `au_ospi` uses the Au's SDR opcodes, 1 byte of write
  padding, never DQS). With the Au bitstream of 2026-12-11, `s2` with
  delay block tap `k2` is clean up to 140 MHz (the DS13313 SDR rating),
  MDMA keeping CLK continuous; `s1` has no clean `y` at 80 MHz. The write
  calibration (`cw<n>`) skips `s < 0` in SDR: a CLK tap on the Au also
  delays its read data, which the Nucleo can't follow without DQS, and at
  140 MHz `j31` broke the Au's instruction sampling. Results: the Au
  README, "SDR on hardware".

Not pursued: memory-mapped mode. It suits devices that act as memory
(code in flash, a RAM or framebuffer), not a link test: the bus speed is
the same, MDMA in indirect mode already keeps CLK running, accesses would
come as short bursts each with its own command, and the Au would need a
real address phase plus the OCTOSPI's read-ahead and NCS timeout. (Using
`lib/ospi_host` in the SDR firmware Nucleo_OSPI is no longer needed
either: SDR is part of this firmware.)

## Pin choice

The H723 has two OCTOSPI peripherals behind an I/O manager (OCTOSPIM) with
two pin ports, P1 and P2. Either peripheral can drive either port. This
project uses **OCTOSPI1 on port 1**. All 10 signals are free with the
**default solder bridges**, and most of them are on Zio connector **CN10**,
where ST labels the QSPI group D26-D31. IO4-IO7 (PE7-PE10) are on the same
connector.

Sources: datasheet DS13313 (pin table and Table 8, alternate functions),
UM2407 (Nucleo-144 MB1364 user manual: Tables 13, 14 and 18-22). The AF numbers
also match the STM32duino core's `PeripheralPins.c` for this variant. Both PDFs
are in `AlchitryAuTests/nucleo_spi`.

| Signal | MCU pin | AF  | Header pin              | Zio name        | Notes                                     |
| ------ | ------- | --- | ----------------------- | --------------- | ----------------------------------------- |
| NCS    | PG6     | 10  | CN10-13                 | D26 (QSPI_CS)   | SB59 ON (default)                         |
| CLK    | PF10    | 9   | CN9-11 (or CN12-42)     | A5              | SB60 ON (default); GND next to it, CN9-12 |
| IO0    | PD11    | 9   | CN10-23                 | D30             |                                           |
| IO1    | PD12    | 9   | CN10-21                 | D29             |                                           |
| IO2    | PF7     | 10  | CN9-26 (or CN11-11)     | D62             | was PE2, see [IO2](#io2-pf7-not-pe2)      |
| IO3    | PD13    | 9   | CN10-19                 | D28             |                                           |
| IO4    | PE7     | 10  | CN10-20                 | D41             |                                           |
| IO5    | PE8     | 10  | CN10-18                 | D42             |                                           |
| IO6    | PE9     | 10  | CN10-4                  | D6              | SB28 ON (default)                         |
| IO7    | PE10    | 10  | CN10-24                 | D40             |                                           |
| DRQ    | PE14    | -   | CN10-8                  | D4              | GPIO input, pull-down                     |
| DQS    | PB2     | 10  | CN10-15                 | D27 (QSPI_CLK)  | pull-down; only used with `q1`            |
| GND    |         |     | CN10-5, 17, 22, 27      |                 | also CN9-12 next to CLK                   |

- In 1-line mode IO0 is the controller's output (like MOSI) and IO1 its input
  (like MISO). Quad mode uses IO0-IO3.
- All of these pins are `_h` I/Os (high-speed capable). The firmware sets them
  to very high speed and turns on the I/O compensation cell, the conditions
  the datasheet's OCTOSPI timings assume.
- Two things to watch while wiring: IO2 goes to CN9-26 (PF7) on the Nucleo.
  Use several ground wires, including CN9-12, which sits next to CLK.

### Why CLK is on PF10 and not PB2

PB2 (CN10-15, "QSPI_CLK") is the obvious CLK pin, but on port 1 it's also the
only **DQS** pin that's free without soldering:

| P1_DQS pin | Conflict                                               |
| ---------- | ------------------------------------------------------ |
| PB2 (AF10) | none, if CLK goes elsewhere                            |
| PA1 (AF12) | Ethernet RMII REF_CLK, driven by the PHY: open SB57    |
| PC5 (AF10) | Ethernet RMII RXD1, driven by the PHY: open SB29       |

DQS is part of the bring-up plan (step 4: DQS, then DTR). Putting CLK on PF10
now keeps PB2 free for DQS, so nothing needs rewiring later. The other CLK
pin, PA3, is AF12 and sits on CN9-1 (A0).

### IO2: PF7, not PE2

IO2 started on PE2 (CN9-14). On hardware (2026-12-04, all jumpers 10 cm)
every line passed up to 95 MHz on 8 lines, and at 100 MHz every READ error
was IO2 alone reading the previous bit (0x30 read as 0x34, 0x25 as 0x21...),
while the other seven lines and all writes were fine. PE2 is the only data
pin that also runs to a second Zio pin (below), which adds track and
capacitance to the line. So IO2 moved to **PF7** (AF10, CN9-26, also on morpho
CN11-11). If IO2 is still the late line on PF7, the cause is on the Au side
(its IO2 pin T7 is paired with NCS).

The original PE2 notes:

PE2 is wired to two Zio pins, CN9-14 (D56, SAI_A_MCLK) and CN10-25 (D31,
QSPI_BK1_IO2). By default SB67 is ON, and UM2407 Table 14 says that in that
case "QSPI_BK1_IO2 cannot be used (D31 of CN10)". So take PE2 from **CN9-14**,
or from morpho **CN11-46**, which is always connected. Alternatively, check
CN10-25 to CN11-46 for continuity. **PF7** (AF10, CN9-26 / CN11-11) is an
IO2 alternative without that question.

### DRQ

Any GPIO would do. PE14 keeps DRQ on CN10. Avoid PE13 (D3): EXTI line 13 is
shared with the user button on PC13, in case DRQ becomes an interrupt.

DRQ is a leftover of the original serial demo from the earlier Au projects
(Teensy SPI, Nucleo_SPI, Nucleo_OSPI). Only the default wait loop uses it
(`wait_sdata()`: DRQ or a `t` command, then one read/write exchange), as
driven by the Au side's `serial_test.py`. The loop tests, PRBS transfers,
calibrations and burn-in are started by the firmware itself and don't
involve DRQ; the Au never raises it for them.

### Pins to avoid

| Pin(s)                       | Port 1 function     | Why not                                                         |
| ---------------------------- | ------------------- | --------------------------------------------------------------- |
| PA7, PB13, PC1, PC5, PA1, PA2 | IO2, IO2, IO4, DQS, IO3/DQS, IO0 | Ethernet PHY (RMII) by default (UM2407 Table 13)  |
| PB0                          | IO1                 | user LED LD1                                                    |
| PB6                          | NCS                 | LPUART1 / VCP option                                            |
| PC2, PC3                     | IO2/IO5, IO0/IO6    | on the LQFP144 only the analog PC2_C/PC3_C exist (+4 ns, 47 MHz DTR) |
| PA3                          | IO2, CLK            | AF6/AF12; fine, but CN9-1 (A0)                                  |

### Port 2

A complete octal set exists on port 2 as well: IO0-IO3 PF0-PF3, CLK PF4, NCLK
PF5, IO4 PF15, IO5 PG1, IO6 PG10, IO7 PG11, NCS PG12, DQS PF12/PG7/PG15. But
its only IO7 pin, PG11, is Ethernet RMII TX_EN (SB27 ON by default), and PG7
is the USB overcurrent input (SB76). Port 1 avoids both.

## OCTOSPI speed (DS13313, Tables 76-78)

At 2.7-3.6 V, 20 pF load:

| Mode                    | Max CLK | Notes                                    |
| ----------------------- | ------- | ---------------------------------------- |
| SDR                     | 140 MHz | input setup 3.0 ns, hold 1.5 ns          |
| DTR without DQS         | 110 MHz | DHQC needed; same setup/hold as SDR      |
| DTR with DQS            | 100 MHz | DHQC needed; data 0 ns setup, 1 ns hold to DQS, DQS-to-data skew at most +-1 ns |

(87 MHz for DTR without DQS is the 1.71-3.6 V figure.) With DHQC the outputs
change a quarter period after each edge: valid at most T/4 + 1.25 ns, held at
least T/4.

## Firmware

`src/main.cpp`: wait for DRQ, then read 196 bytes from the Au and write the
"quick brown fox" text to it. Print `TX: <hex>` / `RX: <hex>` lines and the
elapsed time. Yellow LED = waiting for DRQ, green toggles per transaction,
red = OCTOSPI error. It also holds the serial command parser (the commands
are listed at its top).

Source files (split from the one `main.cpp` on 2026-12-09):

| file | contents |
| ---- | -------- |
| `lib/ospi_host/ospi_host.h/.cpp` | OCTOSPI1 host driver, a library since 2026-12-09 (namespace `ospi`, HAL + CMSIS only, no Arduino, no printing): `init_pins` (the pin table is in `main.cpp`), `set_clk` (with the delay block), `command`, `transmit` / `receive` (HAL, CPU 32-bit, MDMA), `cfg` (lines, delay block, access, MDMA settings), `last_failure`, `stats` (FIFO stall counters, `TIME:` timing) |
| `lib/au_ospi/au_ospi.h/.cpp` | the Au's protocol, a library on top of `ospi_host` since 2026-12-09 (namespace `au`, no Arduino, no printing): `cfg` (dummy cycles, DQS, warmup length), normal / loop / PRBS reads and writes (opcodes and write padding inside), `request_warmup` / `warmup`, `prbs_init` / `prbs_fill`, `valid_seed` (even, not in the top 1 KB), `read_status`, `set_delay` / `set_skew` |
| `test_data.h/.cpp` | loopback data (`loop_data(seed, i, ...)`), transfer seeds (`xfer_seed_of`), harvested transfers (`h...`), crafted patterns (`cp<n>`) and their context settings (`ctx_cfg`, `g...`) |
| `loop_test.h/.cpp` | the `r<n>` runs (`m0`..`m3`) and their settings (`run_cfg`: `n`, `z`, `o`, `v`, `m`), the buffers (`MAX_LEN` = 4096 bytes plus the write padding; loop modes at most `au::LOOP_MAX` = 256), error kinds (`Kind`), `prbs_write_checked` (PRBS write plus status check, also used by `cw<n>`), ERR / PROG / TIME / FIFO / END output |
| `calibrate.h/.cpp` | `c<n>`, `cp<n>`, `ch<n>` (reads), `cw<n>`, `cwh<n>` (writes), `i<n>`, `j<n>` |
| `console.h` | `print_settings`, `print_hex`, `print_bytes`, `stop_requested`, the `set_clk` wrapper that prints its messages, the setting names (defined in `main.cpp`; its command parser is table-driven for the simple settings) |

**CLK:** OCTOSPI1's kernel clock is PLL2R at 2 x CLK (HSE 8 MHz / M 4 = 2 MHz
reference, VCO at 400 MHz or more), and the OCTOSPI prescaler divides it by 2.
That gives any whole MHz with a 50% duty cycle, as in Nucleo_OSPI. The
prescaler of 2 also matters for DHQC, which must not be used with prescaler 1
(register value 0). CLK starts at 10 MHz. The cap is 140 MHz (the SDR limit),
above the DTR rating, for experiments.

**Fixed settings:** SDR instruction and address, Micron memory type (bytes
in order; Macronix mode swaps byte pairs in octal DTR). DTR data (`DDTR`,
`s0`, the default): DHQC on, sample shift off (RM0468: `SSHIFT` must be 0
with DTR data). SDR data (`s1`/`s2`, since 2026-12-11): DHQC off, sample
shift off (`s1`) or on (`s2`), no DQS.

**Serial commands** (end with a newline):

| Command  | Action                                                   |
| -------- | -------------------------------------------------------- |
| `f<MHz>` | set CLK, e.g. `f50` (2..140)                             |
| `l<n>`   | data bus width: `l1`, `l4` or `l8`                       |
| `s<n>`   | data mode: `s0` DTR (default), `s1` SDR, `s2` SDR with the sample shift (as `s1` in Nucleo_OSPI). SDR uses the Au's SDR opcodes (Au bitstream of 2026-12-11 or later), never DQS; `r<n>`, the calibrations and `i`/`j` work the same. Calibrate SDR separately |
| `d<n>`   | dummy cycles before read data, 0..31 (the Au needs 8)    |
| `q<n>`   | DQS for reads: `q0` off (default), `q1` on               |
| `y<n>`   | delay block: `y0` bypassed, `y1`..`y128` unit delay n-1; see below |
| `k<n>`   | delay block tap 1..12 (default 1)                        |
| `w<n>`   | warmup read after a setup: n bytes, even, 0..196 (default 196, `w0` off) |
| `e<n>`   | write data: `e0` the fox text (default), `e1` the bytes just read |
| `t`      | one transaction now, without DRQ (scope checks)          |
| `?`      | print CLK and bus settings                               |
| `r<n>`   | loopback test: n transfers (`r0` until stopped), see below |
| `n<n>`   | bytes per transfer, even, 2..4096 (default 256); loop transfers (`m0`, `m3`, `ch<n>`) too since the Au's 4 KB loop buffer (2026-12-09; `au::LOOP_MAX`; with an older Au bitstream loop reads wrap at 256) |
| `z<n>`   | loopback data seed (default 1)                           |
| `o<n>`   | `r<n>` repeats transfer n (its data, and seed in `m1`/`m2`) on every iteration; `o0` off (default) |
| `v<n>`   | `v1`: hex of the data after each loopback error          |
| `m<n>`   | what `r<n>` runs: `m0` loopback (default), `m1` PRBS read only, `m2` PRBS write only, `m3` loopback with the PRBS bytes (no address phase) |
| `u<n>`   | FIFO access in the data phase: `u0` HAL, a byte at a time (default; CLK stalls between data cycles), `u1` 32-bit, 16 bytes per FIFO check (`r<n>` then prints FIFO stall counts, see below; CLK still stalls, reads a lot from 75 MHz, writes a little: see "Same length test with `u1`" under "u2: MDMA"), `u2` MDMA (data phases of 32 bytes and more, shorter ones as `u1`; with `b2 x32 a2` CLK runs continuously in both directions up to 90 MHz; see "u2: MDMA"), `u3` MDMA with a quiet wait (CPU off the bus for 90 % of the data phase) |
| `b<n>`   | MDMA accesses with `u2`/`u3`: `b0` single 32-bit, `b1` 4-beat bursts on the SRAM side, `b2` 4-beat bursts on both sides, also on `DR` (default; see "u2: MDMA"), `b3` 8-beat bursts on both sides for 32-byte read requests (`x32`), otherwise as `b2` |
| `a<n>`   | MDMA writes whose length isn't a multiple of 4 (`u2`/`u3`): `a0` chained byte step for the last 1..3 bytes, `a1` 16-bit accesses for even lengths, one block (slower than the bus), `a2` (default) the CPU writes the first n % 4 + 16 bytes, the MDMA the rest (see "Write tail") |
| `x<n>`   | MDMA bytes per read request with `u2`/`u3`: `x16` (= FIFO threshold) or `x32` (default; see "32-byte read requests") |
| `c<n>`   | calibrate `y` at the current `k` with n PRBS reads per y (default 1000), see below |
| `cp<n>`  | the same with 12 crafted buffers (crosstalk, isolated pulses, PRBS7 per line, switching, long runs), stored with loop writes; also counts bad reads per IO line |
| `g<L>`, `g<b>:<a>[:<k>[:<hex>]]` | `cp<n>` reads the real bytes around the IO1 crosstalk failure (seed 1 transfer 4366010 byte 171) instead: ±L, or b before and a after, byte 171+k inverted or only the lines in the hex mask flipped; `g0` off (default) |
| `i<n>[:<hex>]` | the Au's input delay: IDELAY tap 0..31 (78 ps each) on all its IO inputs, or on the lines in the hex mask (`i3:81` = IO0 and IO7); prints the taps the Au reports |
| `j<n>`   | the Au's CLK input delay: IDELAY tap 0..31 (the Au samples later, and sends read data later); prints the taps |
| `cw<n>`  | calibrate the Au's write sampling per IO line with n PRBS writes per skew value (default 1000), see below |
| `cwh<n>` | the same with the harvested PRBS transfers (`hp<seed>:<i>`): n writes of each per skew value (default 100), see below |

`s<n>` is no longer the sample shift alone (Nucleo_OSPI): DTR needs it off,
so it only exists as SDR mode `s2`.

**Loopback test** (`r<n>`, driven by AlchitryAuTests
`nucleo_ospi_dtr/loop_test.py`): per transfer the Nucleo writes
pseudo-random data with the Au's loop write (opcode + 0x10: stored, not
echoed, no DRQ), reads it back with a loop read and compares. On a mismatch
it reads again: `READ` = second read right, `WRITE` = same wrong data twice
(stored wrong, or, often, a read error that repeats with the same data), `READ2` = both wrong
differently, `XFER` = HAL error (with the step that failed, e.g.
`write: TC wait`, and the OCTOSPI's `SR`). Only error lines, a progress line per
second (`PROG`) and a summary (`END`) are printed, so it runs at about
17,800 transfers of 256 bytes per second instead of the ~10 lines per
second of the serial round trip. Any character received stops a run.

**PRBS tests** (`m1`, `m2`; Au opcodes `0xA_`/`0xB_`/`0xC_` + lines): the
loopback test can't always tell a read error from a write error, because
both directions are in every transfer. Here each transfer goes one way
only. Its seed (from `z<n>` and the transfer number) goes to the Au in a
32-bit SDR address phase on IO0, and both sides generate the same data
from it (`prbs_fill`: 32-bit Galois LFSR, mask `0x80200003`, as in the Au's
README; a table makes it one lookup per byte, checked against the
bit-by-bit definition at boot). Seeds are always even: in octal DTR the
OCTOSPI clears address bit 0 (RM0468 25.4.8), so an odd seed reached the
Au as seed - 1. Seeds in the top 1 KB also get their top bit cleared:
with `DeviceSize = 32` an indirect transfer whose address + length passes
4 GB is an invalid access (TEF, the data phase never ends), which made
seed 1 transfer 1109269 (seed `0xFFFFFFCA`) time out in both directions.

- `m1` PRBS read: the Au sends, the Nucleo compares. `READ`, or `SEED` when
  a status read shows the Au got another seed.
- `m2` PRBS write: the Nucleo sends, the Au compares, then the Nucleo reads
  the Au's status bytes (bad bytes, first bad byte, bad bits, the seed
  it got). A status that isn't clean is only believed if two reads agree.
  `WRITE`, `SEED` (the Au checked another seed: address phase or opcode),
  `STATUS` (no two status reads agreed: result unknown).

**Calibration** (`c<n>`): only reads depend on `y` (the Au samples writes
with its own IDELAY, see `cw<n>`), so it sweeps `y1`..`y128` at the current `k`
with PRBS reads: n per `y`, a `y` stops early after 10 bad transfers or a
HAL error. Each `y` gets a full OCTOSPI reset (`set_clk`) and a warmup read.
Then `y` is set to the middle of the longest run of `y` values without a
bad transfer (`CALY <y> <bad> <done>` per `y`, then `CAL: clean
y<a>..y<b> ... set y<c>`). If the run reaches `y128` its real middle may be
higher: try the next `k`. No clean `y`, or a character received, leaves
`y` as it was.

**Write calibration** (`cw<n>`, needs the Au design with opcode `0xD0` and
the CLK IDELAY): the Au samples instructions and write data through
IDELAYs on its IO inputs and on its CLK input (0..31 taps, 78 ps each;
power-up data 12, CLK 0). Opcode `0xD0` sets them: address bits 12..8 the
tap, bits 23..16 the lines (0 = all), bit 24 = CLK; no data phase. A data
tap makes the Au sample earlier in each transfer, a CLK tap later.
`cw<n>` sweeps the skew s = data tap - CLK tap from -31 to 31 (s >= 0:
data tap s, CLK 0; s < 0: data 0, CLK tap -s), checks the taps in the
status (bytes 20..28), then sends n PRBS writes, each followed by a status
read: its bad bits (byte 10) say which IO lines failed (a bad status is
only believed if two reads agree; a HAL error, lost write or wrong seed
counts for all lines). An s stops once every line in use has 10 bad
writes. Each line then gets the middle of its own longest clean run; CLK
gets minus the earliest middle and each line's data tap its middle plus
that, so every line samples in the middle of its own window (per-line
deskew). Output: `CALW <s> <bad> <done> <IO0> .. <IO7>` per s (bad writes
on any line, writes done, bad writes per line), `CALW: all lines clean
...`, `CALW: IO<k> clean s<a>..s<b> ..., middle s<m>` per line, then
`CALW: set CLK tap <c>, data taps <d0> .. <d7> (-i j<c>,i<d>:<mask>,...)`.
A line without a clean s, or a character received, sets the taps back.
Use 10,000 or more writes per s: with 1000, errors at 1e-4 and below don't
show and the windows look too wide.

**Write harvesting** (`cwh<n>`, 2026-12-08): the same
sweep, but each s writes the harvested transfers (`hp<seed>:<i>`, the
PRBS data of an `m2` run) n times each instead of new seeds; loop
transfers (`h<seed>:<i>`) are refused, as the Au can only check PRBS data.
AlchitryAuTests `loop_test.py --wauto` harvests them (`m2` runs with each
line's taps just outside its own window), replays them with `cwh<n>` and
sets the final taps itself from the per-line maps (the Au's README,
"Automatic write calibration").

First results (data taps only, before the CLK IDELAY; `l8 q1 k1 u1`): at
70 MHz tap 0 had 6.1e-3 bad writes, tap 5 8.4e-2, more taps worse; at
60 MHz taps 0..15 clean. The Au sampled too early, hence the CLK IDELAY.
Details in the Au's README, "Write calibration". The status reads must work, so
calibrate the reads (`c<n>`) first. It uses the current `u<n>`; with `u0`
the writes stall CLK and test little.

### Transaction format

Settled with the FPGA design (`AlchitryAuTests/nucleo_ospi_dtr`). No address
phase (except the PRBS opcodes below), CLK low while NCS is high (clock mode 0). The instruction is 8 SDR
cycles on IO0, and the opcode tells the Au how many lines the data uses. The
data phase is DTR. The opcodes are made up (only 0x0D is a flash DTR read),
and differ from Nucleo_OSPI's SDR ones, so that a firmware/FPGA mismatch
gives no answer rather than garbage:

| Transaction | `l1`   | `l4`   | `l8`   | Dummy cycles | Data                              |
| ----------- | ------ | ------ | ------ | ------------ | --------------------------------- |
| read        | `0x0D` | `0x6D` | `0x8D` | 8            | 196 bytes, Au -> Nucleo           |
| write       | `0x0E` | `0x3E` | `0x8E` | 0            | 196 bytes + 1 (2 on `l8`) padding |
| loop read/write | opcode + `0x10` |  |    | as above     | loopback test                     |
| PRBS write  | `0xA1` | `0xA4` | `0xA8` | 0            | + 32-bit seed (address phase), PRBS + padding |
| PRBS read   | `0xB1` | `0xB4` | `0xB8` | 8            | + 32-bit seed (address phase), PRBS |
| status read | `0xC1` | `0xC4` | `0xC8` | 8            | 20 status bytes                   |

(Only the PRBS opcodes have the address phase: 32 SDR cycles on IO0,
before the dummy cycles of a read.)

- Per CLK cycle: 8 lines carry 2 bytes, 4 lines 1 byte (high nibble on the
  rising edge), 1 line 2 bits. 1-line data: write on IO0, read on IO1.
- **Write padding:** the Au stores each data cycle at the falling edge after
  it, so it needs one more CLK cycle after the last data. The firmware sends
  1 extra 0xFF byte (2 on 8 lines, keeping the length even); the Au never
  stores it.
- **Even lengths:** octal DTR without DQS needs an even data length (RM0468).
  196 and 198 are.
- The Au has 8 dummy cycles built in; RM0468 recommends at least 6 with DQS.

### Reads: delay block and DQS

In DTR the OCTOSPI samples read data half a cycle after the edge the Au sends
it on. The Au's clock-to-out time (CLK pin to data pin, 3.2-8.3 ns from fast
to slow corner) plus the wires there and back is about that long already
around 50 MHz, so above that the sampling has to move later:

- **`q0` (no DQS):** the delay block delays the OCTOSPI's own sampling clock.
  `y<n>` sets the unit delay (n-1, uncalibrated), `k<n>` the tap; the delay
  is roughly k x the delay of `y<n>` at tap 1. In Nucleo_OSPI, `y128` at tap
  1 was about 5 ns. The Au's timing script prints the delay window per CLK
  rate; it is tuned on the board.
- **`q1` (DQS):** the Au drives DQS (PB2) with the read data: low the cycle
  before, then high with the first transfer of each cycle and low with the
  second. The OCTOSPI samples on DQS, delayed by the delay block (RM0468
  suggests about a quarter period for DTR). The round trip no longer
  matters, only the skew between DQS and the data lines. Wire C9 on the Au
  to PB2 (CN10-15) for this.

Calibration of the delay block isn't used (see Nucleo_OSPI: it saturated on
the 200 MHz kernel clock). A failed transfer calls `HAL_OSPI_Abort`, so the
next one can run.

### DQS errata (ES0491, 2026-12-10)

The STM32H72x/73x errata sheet (ES0491) has three OCTOSPI entries that
matter here:

- **2.8.8, "Single-, dual- and quad-SPI modes not functional with DQS input
  enabled"** (no fix in rev A or Z, no workaround): DQS reads only work on 8
  lines. Seen on hardware: `l1 q1` failed every transfer, also at 10 MHz and
  64 bytes, while `l1 q0` on the same wiring was clean. The PRBS read dumps
  show what the OCTOSPI does: byte k gets the bits of CLK cycle 4k+3 in bits
  7..6 and of cycle 4k+4 in bits 1..0, and bits 5..2 are always 0. The bits
  it keeps are correct, so the Au and the wiring are fine. `l4 q1` happened to
  work (600 bytes 10,000 clean), but ST doesn't support it. The firmware
  prints a warning with the settings when `q1` is on with `l1` or `l4`.
- **2.8.9, "Additional bytes read in indirect mode with DQS input enabled
  when data length is too short"**: with DQS, a read whose data phase has
  fewer cycles than instruction + address + alternate + dummy together may
  receive extra bytes. Here that is 8 + 8 = 16 cycles (32 bytes on `l8`)
  without an address and 8 + 32 + 8 = 48 cycles (96 bytes) for PRBS reads.
  The 30-byte status read and short warmup reads fall under it. Those extra
  bytes would stay in the FIFO and come out first in the next read, which may
  be why the 2-byte warmup read failed line 0 (2026-12-05). `ospi::receive`
  now checks after every read whether anything is left (FLEVEL > 0, or BUSY
  still set) and if so flushes it with an abort (the errata's second
  workaround). `r<n>` prints `LEFTOVER: <n> reads left <b> bytes in the FIFO,
  flushed` before END when that happened. First check (2026-12-10, 80 MHz
  `l8 q1`, `w2`): 10,000 PRBS reads and 10,000 loop transfers of 16 bytes
  (8 data cycles against 48 and 16 before them), 0 bad and no `LEFTOVER:`
  line, so the erratum didn't show here; the check stays as cheap
  insurance (`quicktest_u3.sh` 0 bad, transfers/s unchanged at ~87-92k).
  The old line 0 failure (10 MHz `q1`, `w2` and `w0`) no longer happens
  either: 1,000 loop transfers each, 0 bad, no `LEFTOVER:`. Its cause stays
  unproven; since then the Au got the preamble fix (2026-12-07) and the
  firmware the 32-bit / MDMA data phases.
- **2.8.4, "Odd address alignment and odd byte number not supported at
  specific conditions"** may be the cause of two quirks found earlier: odd
  seeds (address) reached the Au as seed - 1, and the status read had to be
  of even length.

## Bring-up order

1. 10 MHz, 1 line, `q0`: `serial_test.py -i f10,l1`, then `l4` and `l8`.
   This checks the format (which edge the first transfer is on, write
   padding, byte order) before any timing matters.
2. `q1` at 10 MHz (DQS wired), to see that the OCTOSPI accepts the Au's
   DQS.
3. Raise CLK (25, 50, 75, 100 MHz) with `q0`, sweeping `y` (and `k` once one
   tap isn't enough), as was done for SDR.
4. The same with `q1`.

## Results (2026-12-05/06)

8 lines unless noted, `serial_test.py -i ... --length 196` (READ and WRITE
checked). Line counts include line 0 (the default `w196` warmup read).
Details, sweeps and the failure patterns: AlchitryAuTests
`nucleo_ospi_dtr/README.md`, "Results so far".

| CLK     | DQS  | delay          | result                                       |
| ------- | ---- | -------------- | -------------------------------------------- |
| 10 MHz  | `q0` | `y0`           | 1, 4 and 8 lines OK: format confirmed        |
| 10 MHz  | `q1` | `k1 y64`       | 100/100 (DQS needs some delay; `y0` fails)   |
| 50 MHz  | `q0` | `k1 y32..y128` | OK (`y0` 0/50, `y16` 35/50)                  |
| 75 MHz  | `q0` | `k2 y84..y104` | 100/100 each (`k1` is too short)             |
| 100 MHz | `q0` | `k2 y116`      | 1000/1000, but ~1 failure per 1000 lines in longer runs |
| 100 MHz | `q1` | `k1 y48..y76`  | 99/100 each (before the warmup read), `y62` 999/1000 |
| 110 MHz | `q1` | `k1 y60`       | 10000/10000, but fails on some data (lines 25200..25699) |
| 110 MHz | `q1` | `k1 y52`       | **10000/10000** lines 0..9999 and 20000..29999 (220 MB/s) |
| 120 MHz | `q1` | `k1 y52..y68`  | fails: WRITE (Au input timing) and READ      |

These used test lines that are mostly a printable ramp. With random bytes
(`serial_test.py --random`, `q1 k1`):

| CLK     | delay          | result                                       |
| ------- | -------------- | -------------------------------------------- |
| 110 MHz | `y32..y52`     | best 178/200: no clean setting               |
| 100 MHz | `y40..y64`     | best 185/200                                 |
| 90 MHz  | `y48`, `y64`   | 195, 199 of 200                              |
| 80 MHz  | `y56..y104`    | 1-2 failures per 1000 lines at the best `y`; without the Ft board `y80` seed 2 1000/1000, seed 3 fails (line 226) |
| 70 MHz  | `y88..y104`    | 1000/1000 each; **`y96` 10000/10000** (140 MB/s) |
| 75 MHz  | `y76..y100`    | `y84` 10000/10000 (seed 3), **`y88` 10000/10000** (seed 2), reads and writes (`e1`), 150 MB/s |
| 80 MHz  | `y48..y92`     | with extra GND: `y80` 2 x 10000 (seeds 2, 3), `y48..y88` 1000/1000 each, `y96` 999 (IO4) |
| 90 MHz  | ~`y62..y68`    | with extra GND: `y64` 2 x 10000; `y60` ~1e-3 (IO7), `y48` 998, `y72` 997 |

Loopback runs (`r<n>`, setup C, `l8 q1 k1`, 256 random bytes per transfer):

| CLK     | `y`   | transfers | bad | per transfer | READ / WRITE |
| ------- | ----- | --------- | --- | ------------ | ------------ |
| 80 MHz  | `y56` | 100,000   | 7   | 7e-5         | 0 / 7        |
| 80 MHz  | `y68` | 100,000   | 1   | 1e-5         | 0 / 1        |
| 80 MHz  | `y80` | 2 x 1,000,000 (seeds 1, 7) | 0 | < 1e-6 | 0 / 0   |
| 80 MHz  | `y80` | 48,580,114 (seed 3, 46 min) | 0 | < 6e-8 | 0 / 0  |
| 80 MHz  | `y92` | 100,000   | 9   | 9e-5         | 6 / 3        |
| 90 MHz  | `y64` | 261,030   | 47  | 1.8e-4       | 12 / 35      |
| 100 MHz | `y50` | 37,015    | 51  | 1.4e-3       | 9 / 42       |

At 80 MHz the window over long runs is about `y72..y88` (not the
`y48..y92` of 1000-line runs). The `y56` failures were the same transfers
as at 90 MHz `y64`, classed WRITE, and a larger `y` removes them: read
errors from sampling too early, so the 90 MHz errors were probably mostly
reads too.

So the 2 x 10000 clean lines at 90 MHz were luck. The errors are single
bits on IO0, IO1, IO4-IO7 and depend on the data. Most were classed
WRITE, but that class is not reliable: a read error that repeats exactly
looks the same, and the SDR tests showed such errors going away with a
larger `y`. They also depend
on the data (the same transfers failed at 90 and 100 MHz). **80 MHz is the
realistic limit** of this setup; 90 MHz may or may not work depending on
the wiring.

75 MHz was measured after removing the unused Ft board between the Au and
the Br (2026-12-06); the rest with it in place, except the second 80 MHz
result. 75 MHz edges: `y72` 998/1000 (IO3 read 1: ground bounce when 6-7
lines fall at once), `y104` fails (late side). At 80 MHz the two overlap:
`y77` ground bounce, `y84` a short low pulse on IO4, `y80` clean for 1000
lines of seed 2 but not for seed 3. Then one more GND wire (Br to the
Nucleo's Morpho header) was twisted with the IO3 wire: that gave the 80 and
90 MHz results marked "with extra GND". Details: AlchitryAuTests
`nucleo_ospi_dtr/README.md`, "80 and 90 MHz with an extra GND wire".

Writes with random data (`e1`, seed 4): 70 MHz 1000 lines and 100 MHz 438
lines without a WRITE error; 110 MHz 3 WRITE failures in 1000 lines (a 0
read as 1 on IO4/IO5). 70 MHz `q1 k1 y96 e1`: 1000/1000 in both
directions.

Recommended settings per CLK rate, **as of 2026-12-06** (HAL access `u0`,
CLK stalling, Au input delay not calibrated yet). For the current settings
(MDMA `u2`, continuous CLK, calibrated Au taps, 2026-12-09) see "What this
means in practice" at the end, or AlchitryAuTests `nucleo_ospi_dtr/README.md`,
"Recommended settings per CLK rate":

| CLK     | MB/s | settings (`l8 q1`, `w196`) | likely window | data | setup | basis |
| ------- | ---- | -------------------------- | ------------- | ---- | ----- | ----- |
| 10 MHz  | 20   | `q0 y0`, or `q1 k1 y64`    | not critical (`q1` needs `y` > 0) | ramp | A | 20-100 lines |
| 50 MHz  | 100  | `q0 k1 y64`                | `y32..y128`   | ramp | A | 50 lines each |
| 70 MHz  | 140  | `k1 y96`                   | `y88..y104`   | random | A | 10000 |
| 75 MHz  | 150  | `k1 y88`                   | `y76..y100`   | random | B | 2 x 10000 |
| 80 MHz  | 160  | **`k1 y80`**               | `y72..y88` in long runs (`y48..y92` in 1000-line runs) | random | C | `y80` 2 x 10000 lines, 2 x 1,000,000 and 48,580,114 (46 min) loop transfers clean; `y68`, `y92` ~1e-5..1e-4 |
| 90 MHz  | 180  | `k1 y64`                   | none: 1.8e-4 errors per transfer | random | C | 2 x 10000 lines; 261,030 loop transfers: 47 bad |
| 100 MHz | 200  | `k1 y62`                   | `y48..y76`    | ramp only; random best 185/200 | A | 1000 |
| 110 MHz | 220  | `k1 y52`                   | `y48..y56`    | ramp only; random best 178/200 | A | 2 x 10000 |
| 120 MHz | -    | fails (WRITE and READ)     | -             | - | A | - |

Setup: **A** = unused Ft board stacked between the Au and the Br, original
GND wires; **B** = Br directly on the Au; **C** = B plus one extra GND wire,
twisted with IO3 (the current setup). Random data runs use `e1`, so writes
are checked with random data too; lines are 196 bytes from 75 MHz on.

- The windows at 70 and 75 MHz were measured before the extra GND wire.
  70 MHz wasn't measured again; 75 MHz was, with the calibrated write
  taps and more GND wires: `y43..y95` (2026-12-09, see the Au README).
- After the GND change 100 MHz got only one random-data run, a loop run
  at `y50` (1.4e-3 per transfer); no `y` sweep with random data at
  100 MHz, and 110 MHz not at all (start at `y48..y56`).
- 80 MHz is the realistic limit: no error in 2 x 1,000,000 loop
  transfers at `y80`, nor in a 46-minute run of 48.6 million (12.4 GB each
  way, error rate below about 1.5e-11 per bit), with about 8 `y` steps of margin each way (`y68` and
  `y92` already show 1e-5..1e-4). 90 MHz may or may not work, depending on the
  wiring.

Settings to use:

- **Any data: `f80,l8,q1,k1,y80`** (window about `y72..y88`), 160 MB/s, reads
  and writes, with the extra GND wire twisted with IO3. This is the
  realistic limit. `f90,l8,q1,k1,y64` (180 MB/s) may or may not work
  depending on the wiring: 1.8e-4 bad transfers here.
- **Friendly data only:** 110 MHz with DQS, `f110,l8,q1,k1,y52`, and
  100 MHz without DQS, `f100,l8,q0,d8,k2,y116`. Both pass 10000 ramp lines
  and fail random data: ground bounce, short pulses and skew between the
  lines on the jumper wires (AlchitryAuTests `nucleo_ospi_dtr/README.md`,
  "Random data").
- **Up to ~50 MHz without DQS** the delay setting is not critical.
- **Other rates with DQS (`k1`):** start at `y = 10500 / f(MHz) - 54`. The
  best `y` with random data at 70-110 MHz fits this within about 5 steps:
  a quarter period (one step is about 24 ps, uncalibrated) minus about
  1.3 ns of DQS-to-data skew. It gives the centre of the window, not that
  there is a clean one; sweep around it. Details: AlchitryAuTests
  `nucleo_ospi_dtr/README.md`, "Choosing `y`".

What the firmware needed for this:

- **Warmup read:** the first read after a setup (`f l d q k y w`) has
  different latency. A 2-byte throwaway read fixed it at 100-110 MHz but
  not at 10 MHz with DQS; a full 196-byte one (now the default, `w<n>`)
  works at every rate tried.
- **Full OCTOSPI reset in `set_clk`:** after failed 100 MHz reads with the
  delay block on, every later read returned 0x00 until the Nucleo was
  reset. `set_clk` now aborts, switches the delay block off and RCC-resets
  OCTOSPI1 and the I/O manager before each setup.
- **Au side:** SLEW SLOW + DRIVE 8 on its outputs, against switching noise
  on the jumper wires (see "What this means in practice"). DRIVE 4 was
  worse with random data.

## FIFO access and clock stalls (2026-12-07)

`HAL_OSPI_Transmit` and `HAL_OSPI_Receive` move one byte per FIFO access,
with a timeout check per byte: slower than the bus (80 MHz x 2 bytes on 8
lines). When the FIFO runs empty on a write, or full on a read, the
OCTOSPI stops CLK until the software catches up (RM0468 25.4). So with
them (`u0`, the default and all results before 2026-12-07) writes go out a
cycle or two at a time with pauses in between, and reads run continuously
only for the first 32 bytes (the FIFO size).

`u1` (`ospi_transmit` / `ospi_receive`) accesses the FIFO 32 bits at a
time, fast enough that CLK mostly runs continuously; otherwise it does
what the HAL does (FMODE, start, wait for TC, clear it, state READY).

How it was found: PRBS writes (`m2`) at 80 MHz failed about 1 transfer in
65, always in bytes 2..7 and the same transfers at every length (4..256
bytes); the same bytes as loop writes (`m3`) were clean. During the
40-cycle instruction + address phase the CPU gets a few bytes into the
FIFO, those go out back to back, then CLK starts stalling. With `u1` even
the plain loopback test failed at 80 MHz (101 of 384 transfers).

Results with `u1` (setup C, `l8 q1 k1`, 256 bytes):

| CLK    | PRBS reads          | `c<n>` clean `y`            | PRBS writes                |
| ------ | ------------------- | --------------------------- | -------------------------- |
| 80 MHz | `y80` 100,000 clean | `y65..y90` (10,000 per `y`) | ~1 in 4 bad (loopback)     |
| 70 MHz | -                   | `y48..y119`                 | 101 bad in 1,339           |
| 60 MHz | -                   | `y30..y128+`                | 100,000 clean              |
| 50 MHz | -                   | `y20..y128+`                | 100,000 clean              |

So with CLK running continuously reads still pass at 80 MHz, but writes
only up to 60 MHz: single bits, almost always 0 read as 1, mostly IO0/IO1.
Reads have the delay block; the Au samples writes with a fixed IDELAY
(made adjustable and calibrated the same day: `j<n>`, `i<n>`, `cw<n>`,
see the Au README, "Write calibration"). With `u1` the CPU limits the
throughput to about 20-23 MB/s one way; the full bus rate needed DMA
(MDMA, see "u2: MDMA").

### FIFO threshold 16 and stall counters (2026-12-09)

`u1` first polled `SR` for FTF before every 32-bit word (FIFO threshold
4 bytes). Polling `SR` is a slow peripheral read through the AXI-AHB
bridge, so now the threshold is 16 bytes (`FIFO_THRESHOLD`, HAL
`FifoThreshold`; the register field FTHRES is one less) and `u1` moves 16
bytes, four 32-bit words, per FTF:

- write: FTF = at least 16 bytes free, then 4 words go to `DR` without
  looking at `SR` again; the last chunk may be shorter (its last 0..3 bytes
  one at a time).
- read: FTF = at least 16 bytes in the FIFO, read as 4 words; the last
  0..15 bytes are read after TCF (all received; fewer than 16 bytes can't
  fill the FIFO, so no stall).

The threshold also applies to `u0`: the HAL still moves one byte at a time,
but its stall pattern differs from the threshold-4 results above (writes
keep at most ~17 bytes queued, short reads wait for TCF).

With `u1`, `r<n>` also counts stalls, from the `SR` value the loops read
anyway (no extra peripheral access), and prints before `END`:

```
FIFO: write empty <transfers> (<polls>), read full <transfers> (<polls>)
```

write empty = FLEVEL 0 seen while a write still had bytes to queue (CLK
stops, or is about to); read full = FLEVEL 32 seen during a read (CLK
stopped). `<transfers>` = data phases with at least one, `<polls>` = all
polls that saw it. Sampled once per 16-byte chunk, so a short empty/full
between two polls can be missed. Counts every write and read of the run
(also second reads after errors and status reads). `loop_test.py` prints
the line as `Nucleo FIFO: ...`.

Results, 100,000 loop transfers of 256 bytes (setup C, recommended
settings, see the Au README):

| CLK    | write empty   | read full       | transfers/s |
| ------ | ------------- | --------------- | ----------- |
| 80 MHz | 86 (0.09 %)   | 121 (0.12 %)    | 63,735      |
| 90 MHz | 108 (0.1 %)   | 53,691 (54 %)   | 63,694      |

- **Writes keep up at 90 MHz.** A write to `DR` is posted (the CPU does
  not wait for it); per 16 bytes only the `SR` read blocks.
- **Reads keep up at 80 MHz, not at 90.** A read from `DR` blocks until the
  value is back: 5 blocking reads (`SR` + 4 `DR`) per 16 bytes take about
  90-100 ns, between the bus's 100 ns (80 MHz) and 89 ns (90 MHz) per 16
  bytes. At 90 MHz CLK pauses briefly in about half the read data phases
  (~1.4 times each).
- The ~0.1 % left at 80 MHz (and in the 90 MHz writes) is one poll per
  affected transfer: interrupts (SysTick, USB serial) delaying the loop,
  not the loop being too slow. Disabling interrupts during the data phase
  would remove it (not done).
- So the 80 MHz results (with `u1`) had a continuously running clock in
  both directions; at 90 MHz only the writes did, reads and loop runs had
  short pauses that give the lines time to settle (the 90 MHz read margins
  may be a little optimistic). The CPU can't read `DR` faster; reads at
  90 MHz and above with a continuous clock need MDMA.
- The transfer rate (~64,000/s, 16 MB/s each way) is the same at 75, 80 and
  90 MHz: per-transfer overhead (command setup, DRQ, TC, data generation and
  compare) dominates; the two data phases are ~2.8 us of ~15.6 us at 90 MHz.

### u2: MDMA (2026-12-09)

`u2` lets the MDMA move the data phase (`ospi_transmit_mdma` /
`ospi_receive_mdma`), so CLK can run continuously above 80 MHz, mainly
for honest read tests at 90 MHz and up. It will not raise the transfer
rate much (see the last point above).

- Channel 0, programmed directly (no HAL MDMA handle, no interrupts), on
  the OCTOSPI1 FIFO threshold request: one buffer transfer of 16 bytes
  (`FIFO_THRESHOLD`) per FTF, 32-bit single accesses, priority very high.
  The CPU polls for the end and samples `SR` meanwhile.
- Why not the HAL's `HAL_OSPI_Transmit_DMA` / `HAL_OSPI_Receive_DMA`:
  they are interrupt driven (an MDMA handle linked to `hospi.hmdma`,
  `OCTOSPI1_IRQHandler` and `MDMA_IRQHandler`, neither of which STM32duino
  provides, plus completion callbacks), while this firmware is polled and
  sequential. They also make the MDMA block the whole length, which with
  32-bit accesses must be a multiple of 4, so lengths like 258 (256 +
  write padding) would force byte accesses: 4 times as many slow `DR`
  accesses, the very bottleneck `u2` is meant to remove. And polling lets
  the CPU watch `FLEVEL` during the transfer for the stall counters. Same
  reasoning as `u1`, which bypasses `HAL_OSPI_Transmit/Receive` too.
- 32-bit accesses move multiples of 4 bytes: the MDMA moves the first
  `n & ~3`. A write's last 0..3 bytes are a second, chained MDMA step (a
  linked list item, `mdma_tail_node`: byte writes on the next FTF), so the
  CPU never writes `DR` during the transfer. A read's last 0..3 bytes are
  read by the CPU after TC, when the bus is done (can't stall CLK).
- Data phases shorter than 32 bytes (`MDMA_MIN_LEN`, the FIFO size) use
  the `u1` code: a read that fits in the FIFO cannot stall CLK, and the
  MDMA setup would cost more than it saves. Here that is the 2-byte warmup
  and the status reads. Longer than `MDMA_BUF_LEN` (4096) also falls back
  to `u1`.
- The data goes through `mdma_buf`, 32-byte aligned in AXI SRAM: the
  D-cache is on (STM32duino), so the buffer is cleaned before a write and
  invalidated after a read. Its own buffer, because invalidating a caller's
  buffer would also throw away other variables sharing its cache lines.
- Every exit clears `DMAEN`: otherwise `HAL_OSPI_Abort` would call
  `HAL_MDMA_Abort` on a handle this code doesn't use.
- Stall counters: the same `FIFO:` line, but sampled continuously while the
  MDMA works, and an event is a change into empty/full (not every poll
  that saw it), so the event counts are not comparable with `u1`'s; the
  transfer counts are.

Also `u3`: the same MDMA transfer, but the CPU only spins on the DWT
cycle counter (no bus access) for the first 90 % of the data phase, so
its polling can't slow the MDMA down; no `FIFO:` line then. And `b<n>`:
MDMA accesses per 16-byte request, `b0` 4 single 32-bit accesses, `b1` a
4-beat burst on the SRAM side, `b2` (default) 4-beat bursts on both sides,
also on the fixed `DR` address.

With `u2`/`u3`, `r<n>` prints a `TIME:` line before `END`: the data phases
timed with the DWT cycle counter, from the start (write: `DMAEN` set; read:
`AR`/`IR` rewritten) until TC is seen, as excess over the ideal bus time
(8 SDR instruction cycles, dummy cycles on reads, data at 2 bytes per CLK
cycle on 8 lines), min/avg/max in ns. The excess contains fixed overhead
(start latency, NCS, end detection) of the form a ns + b CLK cycles;
measured at several rates, whatever lies above that fit is CLK stalled.

Results 2026-12-09 (setup C, recommended settings per rate, 100,000 loop
transfers of 254 bytes, i.e. 256-byte writes without CPU tail bytes):

- `FIFO:` with `u2` (`b0`): reads full 0 at 75-90 MHz (was 54 % at 90 MHz
  with `u1`). Writes looked empty in ~every transfer, but that was the
  counter counting the normal end-of-write drain before the MDMA reported
  done (fixed: only counted while the MDMA still has bytes). The counter
  samples too slowly for short stalls; the `TIME:` line is the measurement.
- Bufferable writes (`BWM`) to `DR`: no difference (kept). FIFO threshold
  8 instead of 16 (requests earlier, but twice as many): worse, every write
  stalled ~5 times. So the cost per request/access is the problem, not the
  request coming too late.
- 90 MHz `u3`, avg excess write / read: `b0` 669 / 990 ns, `b1` 669 /
  1178 ns, `b2` **207 / 567 ns**. The slow part is the single accesses to
  `DR`; bursts there fix it, and the data stays correct.
- `u3 b2` over 10/75/80/90 MHz: writes 992/261/247/209 ns, which fits
  149 ns + 8.4 CLK cycles at every rate (80 and 90 MHz on or below the fit):
  **writes run with a continuous clock at 90 MHz.** Reads 1010/430/612/567
  ns: 80 and 90 MHz are 150-190 ns above the fit, but `u2` saw the FIFO
  full 0 times in 200,000 reads, so that is the MDMA emptying the last
  bytes after the bus is done, not CLK stalling.
- `u2` vs `u3` with `b2`: 50-120 ns apart; the polling hardly matters any
  more, and `u2` keeps the stall counters.
- Transfer rate: ~55,000/s with `b2` at 90 MHz (`u1`: ~64,000/s): the
  setup and cache handling per transfer cost more than the faster data
  phase saves at 256 bytes.

`quicktest_u2.sh` in the Au directory runs the `quicktest.sh` settings with
`u2` (and the default `b2`), 258-byte writes. First run (1M per rate, 0
bad): one stall at the end of every write at 75-90 MHz, write excess
~480-540 ns instead of ~210-250: the CPU wrote the last 2 bytes after
seeing the MDMA done, by then the FIFO had run empty (CLK paused ~250-300
ns before the last cycle). Hence the chained second step above. Also: the
start time was taken after the transfer start, an interrupt in between
gave negative excess (-894 ns min at 75 MHz); now taken just before. And
the read end is now TC (last byte off the bus) instead of the MDMA being
done, so the read excess shows CLK stalls only.

Then with the chained step (`quicktest_u2.sh`, 1M per rate, 0 bad): write
empty 1 % at 75 MHz, 0.03 % at 80, but still 30 % at 90 (the chained step
waits for FTF, 16 bytes free, and the MDMA must fetch the item first).
Read excess at 80/90 MHz ~200 ns above the fit through 10 and 75 MHz.

**Length test (`u3`, 62 vs 254 bytes, writes 64/256 so no tail bytes):**
stalls scale with the length, fixed overhead doesn't (the ideal time
already does).

| avg excess    | 62 bytes | 254 bytes | difference |
| ------------- | -------- | --------- | ---------- |
| write 75 MHz  | 383 ns   | 378 ns    | -5         |
| read 75 MHz   | 280 ns   | 280 ns    | 0          |
| write 90 MHz  | 394 ns   | 389 ns    | -5         |
| write 80 MHz  | 385 ns   | 363 ns    | -22        |
| read 80 MHz   | 294 ns   | 447 ns    | **+153**   |
| read 90 MHz   | 296 ns   | 465 ns    | **+169**   |

- Writes run with a continuous clock at 75 and 90 MHz.
- Reads at 90 MHz do stall: ~14 ns (about one CLK cycle) per 16-byte
  chunk. The `read full` counter never saw it: either the OCTOSPI stops CLK
  before FLEVEL reaches 32, or the pauses are too short for the sampling.
- The MDMA reads `DR` in indirect mode at ~165 MB/s at most (1587 ns of
  bus time took ~1756 ns): enough for 75 MHz (150 MB/s), borderline at 80
  (160 MB/s, the jump between 75 and 80 seen before), too slow at 90
  (180 MB/s). Writes are posted (no waiting for `DR`), reads are not.
- So the 90 MHz reads, with `u1` and with MDMA, still have short CLK
  pauses; only the 90 MHz writes are new continuous-clock results.
- 80 MHz reads stall too, about as much as at 90 (~one CLK cycle per
  16-byte chunk), 75 MHz not at all: a sharp step, so rather a fixed MDMA
  latency per request (~100 ns from FTF, 16 bytes present, until its first
  read frees FIFO space) than a throughput limit: the next 16 bytes take
  107 ns at 75 MHz, 100 at 80, 89 at 90. **Reads run with a continuous
  clock only up to 75 MHz.** The earlier "80 MHz continuous in both
  directions" (u1, 2026-12-07/09) relied on the same blind `read full`
  counter, so 80 MHz reads probably had these pauses then too.

**Same length test with `u1`** (`TIME:` now also measured for `u1`, data
phases of 32+ bytes; stall time = 254-byte minus 62-byte excess):

| stall per extra 192 bytes | 75 MHz   | 80 MHz   | 90 MHz   |
| ------------------------- | -------- | -------- | -------- |
| `u1` write                | +117 ns  | +196 ns  | +329 ns  |
| `u1` read                 | +1098 ns | +1146 ns | +1282 ns |
| `u3 b2` write             | -5       | -22      | -5       |
| `u3 b2` read              | 0        | +153     | +169     |

- `u1` reads stall heavily at every rate: the CPU empties the FIFO at
  only ~80 MB/s, half the bus rate (192 bytes in ~2.4 us instead of
  1.3). The earlier "90-100 ns per 16 bytes" estimate came from the
  counter and was wrong.
- `u1` writes stall too, more with higher rates.
- The counters were blind to both: `read full` 1.8 % at 75 MHz while CLK
  was stopped for a large part of every read; most likely the OCTOSPI
  stops CLK before FLEVEL reaches 32. `write empty` ~0.1 %.
- `u1`'s higher transfer rate (~61,700/s vs ~54,000/s) is only its lower
  setup cost per transfer.
- **So every `u1` result (2026-12-07 on) had long pauses in the reads and
  short ones in the writes.** The "continuous clock" conclusions based on
  `u1` (reads 80 / writes 60 MHz limit, "80 MHz continuous in both
  directions") don't hold. With `u2`/`u3` and `b2`: writes continuous up
  to 90 MHz (apart from the end-of-write stall in ~30 % of 258-byte
  writes at 90), reads up to 75 MHz, ~1 CLK cycle pause per 16 bytes at
  80-90 MHz.

**32-byte read requests (`x32`, default since 2026-12-09):** the step between
75 and 80 MHz points at a fixed cost per MDMA request, so `x32` lets each
request (still raised at FTF, 16 bytes present) move 32 bytes: half as
many requests per read. When the MDMA reads `DR` before the second 16
bytes have arrived, the OCTOSPI holds that bus access until they have
(RM0468, `OCTOSPI_DR`: "the read operation is stalled until enough data is
present or until the transfer is complete"), so the data stays correct;
the MDMA simply waits in the bus access instead of between requests.
`b2` does a 32-byte request as two 4-beat bursts, `b3` as one 8-beat burst
(allowed: the burst is not larger than the request, and at most 16 beats
on the fixed `DR` address). Writes keep 16-byte requests: they already run
continuously to 90 MHz. Test: the length test above at 80 and 90 MHz,
`u3` with `x16 b2` / `x32 b2` / `x32 b3`; a read 254-62 difference near 0
means continuous CLK.

Result 2026-12-09 (setup C, recommended settings per rate, `u3`, 100,000
loop transfers each), read avg excess:

| read avg excess  | 62 bytes | 254 bytes | difference |
| ---------------- | -------- | --------- | ---------- |
| 80 MHz `x16 b2`  | 281 ns   | 441 ns    | +160       |
| 80 MHz `x32 b2`  | 296 ns   | 296 ns    | **0**      |
| 80 MHz `x32 b3`  | 296 ns   | 312 ns    | +16        |
| 90 MHz `x16 b2`  | 292 ns   | 469 ns    | +177       |
| 90 MHz `x32 b2`  | 281 ns   | 247 ns    | **-34**    |
| 90 MHz `x32 b3`  | 281 ns   | 285 ns    | +4         |

- **With `x32` the reads run with a continuous clock at 80 and 90 MHz**:
  a 254-byte read costs no more over its ideal time than a 62-byte one.
  The -34 ns at 90 MHz is within the spread of the fixed overhead (the
  62-byte read ends in a short 28-byte request).
- So the cost was per request (latency from FTF to the first `DR` read),
  not `DR` read throughput: the "~165 MB/s at most" explanation in the
  length test above was wrong.
- `b2` (two 4-beat bursts per request) is as good as or better than `b3`
  (one 8-beat burst), probably because the first 4-beat burst can start
  with 16 bytes present. `b2` stays the default.
- Writes unchanged (still 16-byte requests), as expected.
- These runs didn't show the bad counts (filtered out by the `grep`); the
  data check is `quicktest_u2.sh` with the new default.
- `quicktest_u2.sh` (still `x32 b3` from the length test, settings persist
  on the Nucleo; the script now sets `b2,x32` explicitly): 0 bad in 1M at
  each of 75/80/90 MHz, read full 0, 90 MHz read excess avg 225 ns (below
  75 MHz's 345). Write empty 0.64 % / 0.013 % / 27 % at 75/80/90: the
  known end-of-write stall of the 258-byte writes (tail bytes).
- Again with `b2,x32` (the defaults): 0 bad in 1M at each of 75/80/90
  MHz, read full 0, read excess avg 285/365/223 ns (90 MHz max 370 ns),
  write empty 0.2 % / 0.015 % / 32 %. **Reads with a continuous clock up
  to 90 MHz, data correct.**

**Write tail: 16-bit accesses (`a1`):** the
258-byte loop writes (256 + 2 padding) still ran the FIFO empty before the
chained tail step in ~30 % of the writes at 90 MHz. Likely cause: during
the block the FIFO level hovers just above the threshold (each 16-byte
request refills it just in time), so there is no slack for the MDMA to
load the linked list item and wait for a new request. Taking the last
16 + tail bytes in the chained step would not change that (the hand-over
happens at the same low-slack moment), so instead `a1` writes even lengths
that aren't a multiple of 4 as one block of 16-bit accesses (8-beat
half-word bursts, still 16 bytes per request; `DR` takes half-word writes
as 2 bytes). No second step at all. `a0` is the old chained byte step (and
still used for odd lengths, `l1`/`l4` padding). Costs twice as many beats
on `DR`, but within one burst per request. Test: `quicktest_u2.sh` with
`a0` and `a1` (write empty and write excess at 90 MHz), and the 64/256 vs
66/258 write excess.

Result 2026-12-09 (100,000 loop transfers, 258-byte writes, `u2 b2 x32`):

| writes          | write empty | write excess avg |
| --------------- | ----------- | ---------------- |
| 90 MHz `a0`     | 35.6 %      | 456 ns           |
| 90 MHz `a1`     | 0.006 %     | **750 ns**       |
| 75 / 80 MHz `a1`| ~0          | 514 / 610 ns (`a0` 447 / 501) |

`a1` moves the counter to ~0 but costs +67 / +109 / +294 ns at 75/80/90
MHz: growing with the rate, so a throughput limit. 16-bit bursts to `DR`
are slower than the bus, CLK pauses all through the write, and the
`write empty` counter misses it (as `read full` missed the `u1` read
stalls). Data correct (0 bad). Not usable; `a0` stays the default.

**Write tail: CPU head (`a2`, default since 2026-12-09):** the odd part moves to
the front instead. Before `DMAEN`, the CPU writes the first n % 4 + 16
bytes (18 of 258) into the empty FIFO (that write starts the transfer):
the odd 1..3 bytes as byte/half-word, then 4 words. The MDMA then writes
the rest (240 bytes) in 32-bit bursts and ends exactly with the last byte:
no second step, no 16-bit bursts. The 18 bytes plus the 8 instruction
cycles give the MDMA's first request ~190 ns at 90 MHz. The padding stays
at the end, where the Au needs it. The `write empty` counter only counts
after the MDMA's first move, so it can't see a stall right after the
head; the `TIME:` write excess is the measure (`a0` 90 MHz: 456 ns, a
256-byte write without tail ~380 ns).

First `a2` run: every write bad, also at 10 MHz, always bytes 10..33. The
MDMA channel was enabled before the CPU's head writes, and it acts on the
FIFO threshold request even while `DMAEN` is still 0: after the CPU's
first 10 bytes it saw 16 bytes free and put its first 16 bytes (data
18..33) in between, then came the CPU's last 8. Fix: the channel is set up
before the head but only enabled after it (`mdma_enable`); with 18 bytes
in the FIFO (14 free) its first request comes once the bus has taken 2.
(Timing of that broken run, for reference: 90 MHz write excess avg 312 ns.)

With the fix (100,000 loop transfers each, `u2 b2 x32`, 258-byte writes;
10 MHz 1000 clean first):

| write excess avg | 75 MHz  | 80 MHz  | 90 MHz  |
| ---------------- | ------- | ------- | ------- |
| `a0`             | 287 ns  | 389 ns  | 367 ns  |
| `a0` other runs  | 378-447 | 478-501 | 456-461 |
| `a2`             | 320 ns  | 301 ns  | 320 ns  |

- 0 bad everywhere; `write empty` 0 with `a2` (`a0`: 0.9 % / 0.01 % /
  26 %).
- `a2` is flat over the rates: fixed overhead only, **writes of any even
  length now run with a continuous clock up to 90 MHz**. `a0` varies
  from run to run with how often the tail stalls.
- At 75 MHz `a0` is ~30 ns faster (it rarely stalls there; the CPU's 18
  bytes cost `a2` a little fixed time). Transfer rate `a2` 54,700/s vs
  53,400/s at 90 MHz.
- `a2` is the default now; `quicktest_u2.sh` sets it explicitly.
- `quicktest_u2.sh` with `b2 x32 a2`: 0 bad in 1M at each of 75/80/90
  MHz; write excess avg 320 / 301 / 320 ns, read 285 / 347 / 221 ns;
  write empty 3 / 9 / 0 (a few per million, probably an interrupt between
  the head and `mdma_enable`; the max excess of ~0.9-1.8 us are such
  interrupts too).

Also found with the PRBS tests: in octal DTR the OCTOSPI clears address
bit 0 (RM0468 25.4.8: the start address must be even; here also with DQS
on), so the PRBS seeds are always even.

### 4096-byte transfers (2026-12-09)

`n<n>` takes 2..4096 bytes since 2026-12-09 (`MAX_LEN`). Only the PRBS
modes use that (`m1`, `m2`, `c<n>`, `cw<n>`, `cwh<n>`): the Au checks PRBS
writes of any length up to 64 KB and sends PRBS reads of any length, but
its loop buffer was 256 bytes then (`au::LOOP_MAX`), so `m0`/`m3` and
`ch<n>` refused longer transfers (`LOOP: refused`, `END ... refused`).
Later the same day the Au got a 4 KB loop buffer (block RAM, see its
README) and `au::LOOP_MAX` became 4096: all modes take 4096 bytes. Changes
for it:

- `MDMA_BUF_LEN` 4096 + 32: at 4096 a 4096-byte write plus its 2 padding
  bytes (4098) would have silently fallen back to `u1`.
- `au::valid_seed` keeps seeds out of the top 64 KB (was 1 KB): a seed is
  also the address, and address + length past 4 GB is an invalid access
  (TEF, the data phase never ends). None of the 5080 harvested PRBS
  transfers lies in the newly excluded range, so their data is unchanged.

**Sweep** (setup C, recommended settings, 100,000 PRBS reads or writes per
line, `--mode read` / `write`, `--length` 64..4096; files `sweep80.txt` /
`sweep90.txt` in the Au directory). TIME excess avg in ns:

| length | 80 `u1` rd | 80 `u1` wr | 80 `u2` rd | 80 `u2` wr | 90 `u1` rd | 90 `u1` wr | 90 `u2` rd | 90 `u2` wr |
| -----: | ---------: | ---------: | ---------: | ---------: | ---------: | ---------: | ---------: | ---------: |
|     64 |        932 |        772 |        723 |        692 |        967 |        781 |        590 |        640 |
|    256 |      2,176 |        969 |        740 |        714 |      2,354 |      1,110 |        687 |        661 |
|   1024 |      7,150 |      1,754 |        778 |        689 |      7,883 |      2,430 |        752 |        772 |
|   4096 |     27,056 |      4,900 |        980 |        690 |     29,981 |      7,709 |      1,020 |      1,174 |

- **0 bad transfers in all 32 runs** (3.2 million, among them 4 x 100,000
  transfers of 4 KB = 1.6 GB), also at 90 MHz `y60`, which has only
  `y59..y61` clean: long transfers need no more margin than 256 bytes.
- `u1`: reads stall about half the time (the CPU reads ~80 MB/s; at 90
  MHz `read full` in every transfer), writes +4.9 / +7.7 us per 4 KB.
- `u2` at 80 MHz: flat, CLK continuous over 4 KB in both directions,
  4096 / 26.8 us = 153 MB/s read, 155 MB/s write on the bus (160 max).
- `u2` at 90 MHz: not quite flat, +430 ns read / +530 ns write from 64 to
  4096 bytes (~2 % of the phase; the FIFO counters don't see it). **Cause:
  `u2`'s own SR polling.** `u3` (the CPU spins on the DWT counter for 90 %
  of the phase) at 4096 bytes, 100,000 each: read excess 605 ns, write
  758 ns, 0 bad, i.e. as at 64 bytes: continuous CLK, 4096 / 23.5 us =
  **174 MB/s on the bus at 90 MHz** (180 max). The SR reads go over the
  same AHB path as the MDMA's DR accesses. So `u3` is the mode for real use
  (`autocal.py --access u3` is the default now, `quicktest_u3.sh`); `u2`
  for its counters, which disturb what they measure above 80 MHz on long
  transfers. At 256 bytes `u2` and `u3` are within noise (`quicktest_u2.sh`
  / `quicktest_u3.sh`, 1,000,000 each at 75/80/90 MHz, 0 bad).
- The transfer rate in MB/s that `loop_test.py` shows is **not** the bus:
  `u2` 4 KB reads at 80 MHz run 6,363/s = 157 us per transfer, of which
  ~27 us on the bus; 4 KB writes are even slower with `u2` (94.6 us per
  transfer) than with `u1` (80.3 us), though `u2`'s bus phase is shorter.
  The rest is CPU work around the transfer. `r<n>` now prints a `STEPS:`
  line that splits it up (below).

**STEPS: line.** Before `END`, `r<n>` prints the average CPU time per
transfer and its parts (DWT cycle counter):

```
STEPS: avg per transfer, ns: total T = fill F + clear C + bus B + check K + status S + other O; bus = command etc. X; write pre P phase H post Q; read pre P phase H post Q
```

- fill: the test data (`prbs_fill`, `loop_data`); clear: `memset` of the
  receive buffer; bus: the `au::` calls of the transfer; check: `memcmp`;
  status: the Au's status read after a PRBS write (`m2`); other: the rest
  of `loop_run`'s iteration (stop check, progress line).
- write / read (data phases of 32+ bytes, `ospi::PhaseTime`): pre = from
  entering the data phase code to the start (MDMA: copy into `mdma_buf`,
  cache clean, MDMA setup), phase = the data phase (ideal + excess, as in
  `TIME:`), post = from TC to the return (MDMA: stop, cache invalidate,
  copy out). command etc. = bus minus those (the command phase setup).

**STEPS results, 4096 bytes, 80 MHz, 100,000 each, 0 bad** (us per
transfer; `steps80.txt` in the Au directory):

| access, mode | total | fill | clear | check | status | command | pre  | phase | post |
| ------------ | ----: | ---: | ----: | ----: | -----: | ------: | ---: | ----: | ---: |
| `u1` read    | 154.9 | 44.8 |  15.0 |  41.7 |      - |     1.1 |  0.3 |  51.5 |  0.3 |
| `u1` write   |  80.0 | 44.8 |     - |     - |    2.8 |     1.2 |  0.3 |  30.6 |  0.1 |
| `u2` read    | 157.5 | 44.8 |  15.0 |  41.7 |      - |     1.1 |  0.7 |  27.7 | 26.3 |
| `u2` write   | 101.8 | 44.8 |     - |     - |    2.8 |     1.1 | 26.2 |  26.4 |  0.2 |
| `u3` read    | 156.5 | 44.8 |  15.0 |  41.7 |      - |     1.1 |  0.7 |  26.7 | 26.3 |
| `u3` write   | 101.8 | 44.8 |     - |     - |    2.8 |     1.1 | 26.2 |  26.4 |  0.2 |

(other ~0.3 us everywhere.) The ideal data phase is 25.8 / 25.7 us.

- **The bus is only 17 % of a `u3` read** (26.7 of 156.5 us). The rest is
  plain memory work on 4 KB: `prbs_fill` 44.8 us (11 ns per byte), the
  `memset` 15.0 us (3.7 ns per byte), the `memcmp` 41.7 us (10 ns per
  byte), and with MDMA the copy through `mdma_buf` (pre on writes:
  `memcpy` + cache clean 26.2 us; post on reads: cache invalidate +
  `memcpy` 26.3 us).
- **Why so slow:** the build uses `-Os` and newlib-nano
  (`--specs=nano.specs`, the STM32duino default), whose `memcpy`,
  `memset` and `memcmp` are size-optimised byte loops. At 550 MHz that is
  2-6 CPU cycles per byte, with the D-cache on. Word-at-a-time loops
  would do 4 KB in a few us.
- **The `u2` write puzzle:** `u1` writes straight from the caller's
  buffer, MDMA writes first copy it into `mdma_buf` (26.2 us); the bus
  phase saves 4.2 us (30.6 -> 26.4), the copy costs 26 us, so `u2`/`u3`
  writes are 22 us slower per 4 KB transfer. Reads: `u1` loses the time
  on the bus (CLK stalls), MDMA in the copy out, so they end up equal.
- `u2` read excess was 1.9 us in this run (980 ns in the sweep with the
  previous build), `u3` 0.9 us: the polling loop's cost depends on the
  code layout; `u3` doesn't care.
- command phase ~1.1 us, status read after a PRBS write 2.8 us.

**Making the CPU work faster (2026-12-09).** Three changes, measured the
same way (4096 bytes, 80 MHz, 100,000 each, all 0 bad; `steps80_fast.txt`,
`steps80_o2.txt`, `steps80_tab.txt` in the Au directory):

1. `ospi_host`: the copies into / out of `mdma_buf` 16 bytes per loop
   (`copy_fast`, unaligned word loads/stores).
2. Test code: word-wise zero / compare (`src/fastmem.h`), `prbs_fill` with
   word stores, and `au::prbs_equal`, which generates the expected PRBS
   while comparing, so a PRBS read needs no fill and no `memcmp` (the
   expected data is only made for an error report). These loops carry
   `optimize("no-tree-loop-distribute-patterns")` (and `noinline` in
   `fastmem.h`), else GCC turns them back into `memset` / `memcmp` calls;
   checked with `objdump`.
3. `-O2` instead of `-Os` (`platformio.ini`, `build_unflags = -Os`).

Then the PRBS from tables: the LFSR is linear over GF(2), so the next 4
output bytes and the state 4 bytes on are each the XOR of one entry per
state byte from 4 tables of 256 words (`prbs_out` / `prbs_next`, 8 KB,
built and checked in `au::prbs_init`), instead of 4 dependent byte steps.

| us per 4 KB transfer | start (`-Os`) | 1+2, `-Os` | 1+2, `-O2` | + PRBS tables |
| -------------------- | ------------: | ---------: | ---------: | ------------: |
| `u3` read            |         156.5 |      120.5 |       84.6 |      **75.3** |
| `u3` write           |         101.8 |      110.2 |       81.2 |      **75.2** |
| `u1` read            |         154.9 |      134.2 |       91.6 |          82.8 |
| `u1` write           |          80.0 |      100.4 |       73.2 |      **67.2** |

- With `-Os` the word-wise PRBS was slower than the byte loop (fill 44.8
  -> 65.3 us): `prbs_word` wasn't inlined, its state went through memory.
  `-O2` fixed that.
- Last column, `u3` read: clear 4.7 + bus 36.8 (command 1.1, pre 0.6,
  phase 26.9, post 8.3) + check 33.5 us. `u3` write: fill 31.7 + bus 40.9
  (command 1.0, pre 13.2, phase 26.4) + status 2.4 us.
- What is left is CPU-bound, not a cache problem: the PRBS loop is ~30
  instructions per word with a dependency chain (~17 cycles per word at
  550 MHz), the zero loop 5 instructions per word (2.5 cycles). Setting
  the Cortex-M7's `ACTLR.DISRAMODE` (no automatic read-allocate mode on
  long store runs, the suspicion for the slow stores; a temporary `p1`
  setting) changed nothing at all (75.3 / 75.2 / 67.2 us either way), so
  it was removed again. `?` now prints a `CPU:` line (core clock, I- and
  D-cache on/off).
- The MDMA bounce buffer is memory-bound: before a write the cache clean
  writes 128 dirty lines of `mdma_buf` back to the AXI SRAM, after a read
  every line misses again (pre 13.2 / post 8.3 us, `u1` ~0.1-0.5 us).
- Without the test work (fill, clear, check, status), what an application
  would see per 4 KB at 80 MHz: `u3` read 36.8 us (111 MB/s), `u3` write
  40.6 us (101 MB/s), `u1` write 32.9 us (125 MB/s): the bounce buffer
  costs MDMA writes more than `u1` loses to CLK stalls.
- `quicktest_u3.sh` on this build (256-byte loop transfers): 0 bad in
  1,000,000 each at 75 / 80 / 90 MHz, TIME excess unchanged (~290-310
  ns), ~70,000 transfers/s instead of ~53,000. Per transfer at 80 MHz
  14.2 us: bus 9.9 (command etc. 2.6 for the two commands, write pre 1.4,
  read post 1.0), `loop_data` fill 3.7 (still byte stores), check 0.5.
- `loop_data` with word stores (same bytes: checked on the PC against the
  old code for every length 1..4100): fill 3.7 -> 0.8 us, 11.4 us per
  transfer at 80 MHz, **~87,000 transfers/s** (75 / 80 / 90 MHz: 85,600 /
  87,200 / 90,700), 0 bad in 1,000,000 each, TIME unchanged. What is left
  per 256-byte loop transfer is mostly the bus calls (10 us: two commands
  2.6, write pre 1.4, the two data phases 4.1, read post 1.0, the rest
  waiting for TC / MDMA).

**64-bit accesses (2026-12-13).** Same measurement (4096 bytes, 80 MHz
`f80,s0,l8,q1,k1,y60,u3,b2,x32,a2,j11,i1:9,i0:2,i12:4,i16:50,i4:a0`,
100,000 each, all 0 bad; `steps80_64bit.txt` in the Au directory has the
first read / write pair):

1. `fast_zero` (`src/fastmem.h`) and the zeroing in `au::loop_read`: 32
   bytes per loop in 64-bit stores (GCC emits `VSTR`/`STRD`). Needs 8-byte
   alignment (an unaligned `STRD` faults even on normal memory), so
   `txbuf` / `rxbuf` / `rxbuf2` are `alignas(8)`; `loop_read` keeps the
   word loop for other pointers.
2. `copy_fast` (`ospi_host`), both sides 8-byte aligned: 32 bytes per loop
   in 64-bit loads / stores. Reads (`mdma_buf` -> `rxbuf`) take it.
3. `copy_fast`, `a2` writes: on 8 lines DTR every write has 2 padding
   bytes (4096 -> 4098), so `a2` always applies and the copy starts at
   `txbuf + 18`, 2 bytes past a word boundary. No byte head can align both
   sides (n - h must be a multiple of 4, so h = 2 mod 4). Shift-merge
   instead: aligned word loads, each output word `(w[i] >> 16) | (w[i+1]
   << 16)`; checked on the PC against `memcpy` (source offsets 0..7,
   lengths 0..4100). SDR (1 padding byte: offsets 1 / 3) first kept the
   word loop, see "At 90 MHz DTR and 140 MHz SDR" below.

| us per 4 KB transfer, `u3` | before (`steps80_tab`) | 1+2 | + 3 |
| -------------------------- | ---------------------: | ---: | -------: |
| PRBS read (`m1`) total     |                   75.3 | 72.2 | **72.2** |
| - clear                    |                    4.7 |  1.7 |      1.7 |
| - post                     |                    8.3 |  7.8 |      7.8 |
| PRBS write (`m2`) total    |                   75.2 | 72.9 | **69.3** |
| - pre                      |                   13.2 | 11.8 |      8.2 |
| loopback (`m0`) total      |                      - | 95.7 | **91.8** |
| - command etc.             |                      - |  7.8 |      3.8 |

- The unaligned word loads were the cost on writes, not the 32-bit width:
  4094-byte writes (4096 with the padding, no `a2` head, both sides
  aligned) had pre 6.9 us against 11.8 us for 4096 with the word loop.
  Unaligned loads paired into 64-bit stores gained nothing (GCC emits one
  `STRD` + 2 `STR` per 16 bytes, the loads stay unaligned), so that path
  was dropped.
- Read post gained only 0.5 us: after the cache invalidate every line of
  `mdma_buf` misses, so the copy out waits for the AXI SRAM, not for
  instructions.
- `m0` command etc. holds `loop_read`'s zeroing: 7.8 -> 3.8 us (the 1+2
  column already has 2 and 3). Fill (`loop_data`) is 11.3 us.
- `fast_equal` (`m0` check), both sides 8-byte aligned: 32 bytes per loop
  in 8 `LDRD`s, 6.4 -> 4.8 us per 4 KB, `m0` total 91.8 -> 90.2 us
  (11,052 transfers/s). The `LDRD`s are inline asm (`FASTMEM_LDRD`): from
  plain 64-bit loads GCC kept one `LDRD` and split the rest into `LDR`s,
  as the XORs are 32-bit. Mismatches still caught: `y1` (far outside the
  read window) gave 101 bad of 101, wrong bytes anywhere in 0..4095.
- Changes under ~1 us between builds are code / buffer layout: with 1+2
  the PRBS write fill went 31.7 -> 30.7 us and the read check 33.5 -> 34.0
  us, though that code didn't change.
- Also 0 bad with 1+2: `quicktest_u3.sh` (256-byte loop transfers,
  87,500 / 89,200 / 92,600 transfers/s at 75 / 80 / 90 MHz) and PRBS
  reads / writes of 4094, 4090, 34, 30 and 2 bytes, 100,000 each (the
  tail loops; those writes have no `a2` head). With 3, PRBS writes of
  4092, 100 and 36 bytes, 100,000 each, 0 bad: the shift-merge with a 12 /
  4 / 4-byte tail (at 4096 its copy is 4080 bytes, no tail; 20 bytes is
  below the 32-byte MDMA minimum, `u1`). 4092 had pre 9.0 us against 8.2
  at 4096, unexplained (the tail is only 3 word loads).

**At 90 MHz DTR and 140 MHz SDR (`test_everything.sh`, 2026-12-13).** All
14 steps pass with 1..3 and `fast_equal`; against the 2026-12-12 run (us
per transfer, `u3`):

| step                 | DTR 90 before | DTR 90 now | SDR 140 before | SDR 140 now |
| -------------------- | ------------: | ---------: | -------------: | ----------: |
| loopback 4096 B      |          94.0 |   **84.3** |          106.8 |    **99.6** |
| - write pre          |          13.2 |        9.3 |           13.2 |        11.8 |
| - read post          |           8.2 |        7.7 |            8.3 |         7.8 |
| - check              |           6.1 |        4.8 |            6.1 |         4.8 |
| - command etc.       |           7.8 |        3.8 |            7.8 |         3.9 |
| loopback 256 B       |         10.82 |      10.29 |          11.53 |       11.16 |
| PRBS read 256 B      |          7.90 |       7.61 |           8.03 |        7.75 |
| PRBS write 256 B     |          9.47 |       9.35 |           9.57 |        9.58 |

- DTR 90 MHz 4 KB loopback: ~10,600 -> 11,781 transfers/s (+11 %). The
  256-byte PRBS steps hardly move: there the PRBS loops (untouched) and
  the status read dominate.
- SDR writes missed the shift-merge: 1 padding byte, so a 4096-byte write
  is a 4097-byte phase, h = 17, the copy starts 1 byte past a word
  boundary and took the word loop (write pre 11.8 us against 9.3 for
  DTR). Hence `copy_merge<OFF>` for offsets 1, 2 and 3 (shifts 8 / 24,
  16 / 16, 24 / 8; checked on the PC against `memcpy` as before, also
  with AddressSanitizer / UBSan). On the board, SDR 140 MHz, 0 bad: 4 KB
  loopback write pre 11.8 -> 9.6 us, total 99.6 -> 97.4 us (10,208
  transfers/s); PRBS writes of 4096 / 4094 bytes (offset 1 / 3) pre 8.4 /
  8.5 us, like offset 2 on DTR (8.2); 100 and 38 bytes (with a tail) 0
  bad, 100,000 each.
- Calibration windows unchanged (the changes move data in RAM, not bus
  timing): DTR 90 read `y42..y71` -> `y43..y71`, writes `s-13..s1` ->
  `s-14..s0` (same widths); SDR 140 read `y81..y126` -> `y77..y128`,
  writes `s0..s26` both times. Serial round trip 300 / 300 OK on both.

## Long runs at 80 MHz (2026-12-07)

With `u1` and the Au's write calibration, the 80 MHz setting is
`-i f80,l8,q1,k1,y81,u1,i0,j17,i2:fe,i4:30`: 20,000,000 loop transfers of
256 bytes clean. Getting there needed runs of millions of transfers. The
read window is only `y79..y83`, set by two patterns that random data hits
about once in a million transfers:

- early edge: IO0 rising next to a low IO1 while six lines fall
  (`FC 01 DB`, seed 1 transfer 4366010), which fails on every replay at
  `y77`;
- late edge: the soft tail of random data (4.5e-6 at `y86`).

A third, the Au's preamble sending the previous read's last bytes, was
fixed in the Au. `o<n>` (`loop_test.py --only`) replays one transfer, so
a pattern like that fails, or not, on every try. The `c<n>` calibration
(PRBS reads, `y64..y88`) misses both edges. Details in the Au README
("Long runs at 80 MHz").

`cp<n>` tries crafted data instead (`pattern_fill`: 144 three-byte
crosstalk and pulse chunks in 8 buffers, plus PRBS7 per line, its
inverse, switching and long-run buffers). It found `y61..y101`: milder
than random data. With `g...` (`context_fill`) the real bytes around the
failure showed why: `50 81 FC 01` (three bytes before byte 171) are
enough, `81 FC 01` are not. Flipping single lines (`g3:0:<k>:<mask>`)
showed that about 18 specific bits of those three bytes are needed:
it depends on which wires switch over about 19 ns, likely ringing in the
shared ground return. That is specific to this setup, and no generic
pattern set can cover it completely. Details in the Au README ("Pattern
calibration"). The next step (built 2026-12-08, Au README "Harvesting at
80 MHz") was harvesting: collect the transfers that fail in random runs
just outside the PRBS window and calibrate by replaying them.

## Au side

`AlchitryAuTests/nucleo_ospi_dtr`. The same pins as `nucleo_ospi`, plus DQS
on C9. The wiring table is in that README.

## What this means in practice

Findings from one board at one temperature, on jumper wires, with an FPGA
as the OSPI device (results in AlchitryAuTests/nucleo_ospi_dtr/README.md). In short: octal DTR works, with any
data, up to 80 MHz with DQS on this wiring, after adding one GND wire
twisted with IO3 (75 MHz without it), **but only while the HAL's
byte-by-byte FIFO access makes CLK stall between data cycles**. With CLK
running continuously (`u1`) reads still pass at 80 MHz, writes only up to
60 MHz (see "FIFO access and clock stalls"). 90 MHz may or may not work
depending on the wiring (1.8e-4 errors per transfer here, stalled clock).
100-110 MHz passes long runs with friendly data and fails with random data.

**Update 2026-12-08**, with CLK running continuously (`u1`), the Au's write
sampling calibrated per line (`cw<n>`, `cwh<n>`), reads calibrated on
harvested transfers (`ch<n>`, all driven by the Au's `autocal.py`), and GND
wires twisted with CLK, IO3, IO1 and IO4: **80 MHz is clean in both
directions with margin** (`-i f80,l8,q1,k1,y66,u1,j17,i0:1,i5:2,i18:4,i6:8,i11:10,i8:a0,i21:40`,
44 clean `y` values, 20,000,000 loop transfers and 5,000,000 writes
clean). **90 MHz passes the same verification but has no write margin on
IO0** (`-i f90,l8,q1,k1,y63,u1,j15,i0:1,i4:2,i18:4,i5:8,i10:10,i8:a0,i22:40`;
IO0's write window is 2 taps). Details: AlchitryAuTests
`nucleo_ospi_dtr/README.md`, "Second run: IO1 and IO4 twisted with GND".

**Update 2026-12-09:** `u1` turned out not to keep CLK running either:
reads stall about 1 us per extra 192 bytes from 75 MHz, writes a little
(see "u2: MDMA", "Same length test with `u1`"). With MDMA (`u2 b2 x32 a2`) CLK runs
continuously in both directions up to 90 MHz, and `autocal.py --access u2`
recalibrated all three rates on the same wiring; each passed 20,000,000
loop transfers and 5,000,000 PRBS writes:

| CLK    | `-i` | reads: clean `y` (harvested) | IO0 write window |
| ------ | ---- | ---------------------------- | ---------------- |
| 75 MHz | `f75,l8,q1,k1,y69,u2,b2,x32,a2,j17,i0:1,i4:2,i17:4,i5:8,i10:10,i8:20,i19:40,i7:80` | `y43..y95` (53) | 22 taps |
| 80 MHz | **`f80,l8,q1,k1,y62,u2,b2,x32,a2,j16,i0:1,i4:a,i17:4,i10:10,i7:a0,i21:40`** | `y41..y83` (43) | 14 taps |
| 90 MHz | `f90,l8,q1,k1,y60,u2,b2,x32,a2,j15,i0:1,i4:2,i17:4,i3:8,i10:10,i8:20,i22:40,i7:80` | `y59..y61` (3) | 3 taps |

**80 MHz (160 MB/s) is the rate to use, with margin on both sides**; 75
and 80 MHz barely changed from `u1`. At 90 MHz the read window shrank from
10 to 3 `y` values: the `u1` stalls had helped the reads there. 90 MHz
passes, without margin (`j17` 1.7e-5, IO0). Writes barely changed, as `u1`
writes stalled much less. Details: AlchitryAuTests
`nucleo_ospi_dtr/README.md`, "Third run: MDMA (`u2`), continuous clock".

**Update 2026-12-10:** with GND wires twisted with IO0 and IO7 as well,
**90 MHz has margin**: `-i f90,l8,q1,k1,y59,u3,b2,x32,a2,j9,i1:1,i0:a,i12:4,i6:10,i3:20,i15:40,i4:80`,
19 clean `y` values (`y50..y68`), IO0 write window 18 taps (was 3),
20,000,000 loop transfers and 5,000,000 writes clean, `y` ±2 and `j` ±2
clean. 75 and 80 MHz recalibrated on that wiring gained as much:

| CLK    | `-i` | reads: clean `y` (harvested) | narrowest write window |
| ------ | ---- | ---------------------------- | ---------------------- |
| 75 MHz | `f75,l8,q1,k1,y65,u3,b2,x32,a2,j12,i1:9,i0:2,i12:4,i7:10,i3:20,i14:40,i4:80` | `y29..y102` (74) | 28 taps (IO5) |
| 80 MHz | **`f80,l8,q1,k1,y59,u3,b2,x32,a2,j11,i1:9,i0:2,i12:4,i7:10,i3:20,i15:40,i4:80`** | `y33..y86` (54) | 21 taps (IO5) |
| 90 MHz | `f90,l8,q1,k1,y59,u3,b2,x32,a2,j9,i1:1,i0:a,i12:4,i6:10,i3:20,i15:40,i4:80` | `y50..y68` (19) | 12 taps (IO5) |

100 MHz has no clean `y` on this wiring. Details: AlchitryAuTests
`nucleo_ospi_dtr/README.md`, "Fourth run: IO0 and IO7 twisted with GND".

**1. Use DQS for reads.** Without DQS the H7 samples on its own clock, after
the round trip CLK out -> device clock-to-out (3-8 ns on the Au) -> wires
back, while a DTR transfer at 100 MHz lasts 5 ns. The delay block has to
make up most of that, and the window was one `y` step wide (`k2 y116`):
temperature, supply or another board would move it. With DQS only the skew
between strobe and data counts, so the window no longer depends on the
round trip. That is why octal flash and HyperRAM (RWDS) have a strobe.
Without one, DTR at these rates needs short PCB traces, a fast device and a
calibrated delay.

**2. Test with random data.** A test line that is mostly a printable ramp
passed 10000/10000 at 110 MHz and 1000/1000 at 100 MHz; random bytes
(`serial_test.py --random`) failed 1 line in 10 at the same settings, and
no `y` was clean at 80-110 MHz (before the GND wire twisted with IO3). Ramps and text rarely put a single short
pulse on one line, or switch most lines the same way at once. A test that
never sends the worst patterns measures the best case.

**3. Signal integrity sets the limit, not the logic.** Three effects, all
from 10 cm jumper wires with a few GND wires:
- ground bounce: when 6-7 outputs fall together, a line that stays low
  reads 1 (rising together: a line that stays high reads 0). Sampling later
  avoids it, until the next effect starts.
- short pulses: a single low transfer between two highs (6-7 ns at
  70-80 MHz) arrives too narrow and reads 1. Weaker drivers make it worse:
  DRIVE 4 on the Au cured the ground bounce but broke more pulses.
- skew between lines: IO3 settles last, IO4/IO5 change first, and DQS
  samples all lines at one moment.

With the original GND wires these windows didn't overlap at 80 MHz and up.
One extra GND wire, twisted with IO3, changed that: 80 MHz got a window
(about `y72..y88` over millions of transfers) and 90 MHz almost none. Ground is the weak point of a jumper
wire setup. On a real board: solid
ground plane, short equal-length traces, ground between the signals, series
termination; then the 100+ MHz the H7 is rated for becomes realistic.

**4. Do a dummy read after every OCTOSPI reconfiguration.** After a clock
or delay block change the first read had different latency (shifted by a
cycle), at 10 MHz with DQS and from 75 MHz up. A 2-byte throwaway read was
not always enough, a full-length one was (`w196`). Flash drivers often hide
this by reading the ID or SFDP first. Root cause unknown; it may come from
setting the delay block by hand, without its calibration.

**5. Writes looked like the easy direction, but weren't.** All the write
results in this point were with CLK stalling between data cycles. With CLK
running continuously, writes fail from 70 MHz (60 MHz clean): see "FIFO
access and clock stalls". A test whose software is slower than the bus
doesn't measure the bus. With DHQC the H7 shifts its outputs by
a quarter cycle, so the data arrives centred on the clock edges. With
random data (Nucleo `e1`: write back what was read) writes were clean at
70 MHz (1000 lines), 75, 80 and 90 MHz (2 x 10000 lines each) and 100 MHz (438 lines, while reads failed 1 line in
15), and failed 3 lines in 1000 at 110 MHz: a 0 read as 1 on IO4/IO5. With
the fox text they had passed up to 110 MHz; at 120 MHz the FPGA's input
timing was the limit, not the H7. The much longer loopback runs found
errors at 90 and 100 MHz too, but can't reliably say in which direction.

**6. 999/1000 is not a pass for a product.** One failing line in 1000 is a
1e-3 error rate. A product needs zero errors over billions of transfers,
over temperature and supply. So: run well inside the window, centre the
delay, calibrate at startup, and use CRC or read-back where data matters.

**7. FPGA as the OSPI device.** Check the differential pair partner of NCS
and CLK: here a data line glitched NCS through its pair partner (fixed with
a chip-select glitch filter). An FPGA's clock-to-out (3-8 ns) is much worse
than a memory chip's, so an FPGA peripheral needs DQS even more.

Bottom line: on jumper wires with an extra GND wire twisted with IO3, octal
DTR with DQS is reliable for any data at 80 MHz (`k1 y80`, window about
`y72..y88`, 48.6 million random 256-byte loopback transfers in 46 minutes, plus 2 x 1,000,000, without an
error), **with the HAL's stalling FIFO access**. With CLK running
continuously, reads still hold at 80 MHz but writes only up to 60 MHz, with
the Au's fixed input delay (the write calibration came next, see below).
With the stalled clock, 80 MHz is the realistic limit of this setup. 90 MHz (`k1 y64`) may
or may not work depending on the wiring: it passed 2 x 10000 random lines,
but the loopback test found 1.8e-4 errors per transfer. For another rate, start at
`y = 10500 / f(MHz) - 54` and sweep. The higher rates need a proper board,
not other settings.

Since then (2026-12-08, see the update at the top of this section), with
the write calibration done and GND wires twisted with IO1 and IO4 as well:
80 MHz is clean with margin to spare, 90 MHz is clean without margin
(IO0 writes). Every GND wire twisted with the worst line moved the limit
up: the ground return limits this setup. Those 2026-12-08 results were
with `u1`, which still stalled CLK; recalibrated with MDMA (`u2`, a truly
continuous CLK, 2026-12-09) the conclusion holds: 80 MHz with margin
(`y62`), 90 MHz passing with 3 `y` values and 3 IO0 write taps. With
IO0 and IO7 twisted with GND too (2026-12-10), 90 MHz has margin as well
(19 `y` values, IO0 18 taps): one more GND twist, one more step up.
