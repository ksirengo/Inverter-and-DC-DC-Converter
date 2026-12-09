/* Minimal test helpers for the host-side tests. */
#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include <stdio.h>
#include <math.h>

#ifndef M_PI   /* not defined by strict C99 headers on Windows */
#define M_PI 3.14159265358979323846
#endif

static int g_failures = 0;
static int g_checks   = 0;

#define CHECK(cond, ...)                                                    \
    do {                                                                    \
        g_checks++;                                                         \
        if (!(cond)) {                                                      \
            g_failures++;                                                   \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                   \
            printf(__VA_ARGS__);                                            \
            printf("\n");                                                   \
        } else {                                                            \
            printf("  ok   ");                                              \
            printf(__VA_ARGS__);                                            \
            printf("\n");                                                   \
        }                                                                   \
    } while (0)

#define TEST_SUMMARY()                                                      \
    (printf("%d checks, %d failures\n", g_checks, g_failures),              \
     (g_failures == 0) ? 0 : 1)

#endif
