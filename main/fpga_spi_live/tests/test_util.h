#pragma once
// Minimal host-test harness shared by the V5 MCU tests.
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>

static int g_pass, g_fail;
#define CHECK(cond) do { if (cond) { g_pass++; } else { g_fail++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); if (_a == _b) { g_pass++; } \
    else { g_fail++; printf("FAIL %s:%d: %s == %s (%lld vs %lld)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

static inline void hexdump(const char *label, const uint8_t *b, size_t n)
{
    printf("  %s (%zu):", label, n);
    for (size_t i = 0; i < n; i++) printf(" %02X", b[i]);
    printf("\n");
}

static inline int check_bytes_impl(const char *file, int line, const char *what,
                                   const uint8_t *got, size_t got_n, const uint8_t *exp, size_t exp_n)
{
    if (got_n == exp_n && (exp_n == 0 || memcmp(got, exp, exp_n) == 0)) { g_pass++; return 1; }
    g_fail++;
    printf("FAIL %s:%d: %s\n", file, line, what);
    hexdump("got", got, got_n);
    hexdump("exp", exp, exp_n);
    return 0;
}
#define CHECK_BYTES(what, got, got_n, exp, exp_n) check_bytes_impl(__FILE__, __LINE__, what, got, got_n, exp, exp_n)

static inline int test_summary(const char *name)
{
    printf("%s: %d passed, %d failed\n", name, g_pass, g_fail);
    return g_fail ? 1 : 0;
}
