// Word-at-a-time zero / compare for the test buffers. newlib-nano (the
// STM32duino default) has byte-loop memset / memcmp: 15 / 41.7 us for 4 KB
// at 550 MHz (STEPS:, 2026-12-09). fast_zero needs an 8-byte aligned
// pointer; fast_equal takes any (Cortex-M7, normal memory). no-tree-loop-distribute-patterns: else GCC may turn the
// loops back into memset / memcmp calls; noinline so that attribute can't
// get lost by inlining into a caller without it.
#pragma once
#include <stdint.h>
#include <string.h>

// Sets p[0..n) to 0: 32 bytes per loop as 4 64-bit stores (STRD on the
// M7's 64-bit AXI bus), the last 0..31 bytes singly. Replaces memset for
// the receive buffers. p MUST be 8-byte aligned (the buffers are alignas(8)):
// unaligned STRD faults even on normal memory.
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
static void fast_zero(uint8_t *p, uint32_t n) {
  uint64_t *q = (uint64_t *)__builtin_assume_aligned(p, 8);
  uint32_t k = 0;
  for (; k + 32 <= n; k += 32, q += 4) {
    q[0] = 0;
    q[1] = 0;
    q[2] = 0;
    q[3] = 0;
  }
  for (; k < n; k++) {
    p[k] = 0;
  }
}

// True if a[0..n) == b[0..n), 16 bytes per loop. Always compares everything
// (no early exit), so the time doesn't depend on the data.
[[gnu::noinline, gnu::optimize("no-tree-loop-distribute-patterns")]]
static bool fast_equal(const uint8_t *a, const uint8_t *b, uint32_t n) {
  uint32_t k = 0;
  uint32_t diff = 0;
  for (; k + 16 <= n; k += 16) {
    uint32_t a0, a1, a2, a3, b0, b1, b2, b3;
    memcpy(&a0, a + k, 4);
    memcpy(&a1, a + k + 4, 4);
    memcpy(&a2, a + k + 8, 4);
    memcpy(&a3, a + k + 12, 4);
    memcpy(&b0, b + k, 4);
    memcpy(&b1, b + k + 4, 4);
    memcpy(&b2, b + k + 8, 4);
    memcpy(&b3, b + k + 12, 4);
    diff |= (a0 ^ b0) | (a1 ^ b1) | (a2 ^ b2) | (a3 ^ b3);
  }
  for (; k < n; k++) {
    diff |= a[k] ^ b[k];
  }
  return diff == 0;
}
