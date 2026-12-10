# Working in this repo

## Reading files: be frugal
- Never read a file whole when you only need part of it. Grep first, then Read with offset/limit around the hits.
- Own sources are in `src/` (and `include/`, `lib/` if present). Ignore `.pio/` when searching: it holds downloaded libraries and build output.
- Generated/large files: never read whole, only grep or read small ranges:
  - `.pio/build/*/firmware.map` (~600 KB): grep for the symbol or section you need (e.g. `.bss`, `.data`, a function name).
  - `.pio/libdeps/`: third-party library code (some files >1 MB, e.g. font tables); grep for the function/declaration you need, never read whole.
  - `.sconsign*.dblite`, `*.a`, `*.elf`, `*.bin`, `*.hex`: binary, don't read.
  - Build output / serial logs: grep for `error`, `warning`, or tail the last ~50 lines.
- Don't re-read a file already read in this session unless it changed.
- `README.md` is large (~80 KB): grep for the relevant heading and read that section only.
