// Word-at-a-time zero / compare for the test buffers. newlib-nano (the
// STM32duino default) has byte-loop memset / memcmp: 15 / 41.7 us for 4 KB
// at 550 MHz (STEPS:, 2026-12-09). Unaligned pointers are fine (Cortex-M7,
// normal memory). no-tree-loop-distribute-patterns: else GCC may turn the
// loops back into memset / memcmp calls; noinline so that attribute can't
// get lost by inlining into a caller without it.
#pragma once
#include <stdint.h>
#include <string.h>

// Sets p[0..n) to 0: 4 bytes per loop, the last 0..3 bytes singly.
// Replaces memset for the receive buffers.
__attribute__((noinline, optimize("no-tree-loop-distribute-patterns")))
static void fast_zero(uint8_t* p, uint32_t n)
{
  uint32_t k = 0;
  const uint32_t z = 0;
  for (; k + 4 <= n; k += 4) {
    memcpy(p + k, &z, 4);
  }
  for (; k < n; k++) {
    p[k] = 0;
  }
}

// True if a[0..n) == b[0..n), 16 bytes per loop. Always compares everything
// (no early exit), so the time doesn't depend on the data.
__attribute__((noinline, optimize("no-tree-loop-distribute-patterns")))
static bool fast_equal(const uint8_t* a, const uint8_t* b, uint32_t n)
{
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
