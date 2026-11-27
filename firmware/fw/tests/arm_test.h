/* Minimal test harness: each executable runs one named scenario (argv[1]),
 * registered as its own CTest entry, like WBR tests/test_fw8_safety.c. */
#ifndef ARM_TEST_H
#define ARM_TEST_H

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        g_checks++;                                                            \
        if (!(cond)) {                                                         \
            g_fail++;                                                          \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                  \
    do {                                                                       \
        const double a_ = (double)(a);                                         \
        const double b_ = (double)(b);                                         \
        g_checks++;                                                            \
        if (!(fabs(a_ - b_) <= (double)(tol))) {                               \
            g_fail++;                                                          \
            printf("FAIL %s:%d: %s=%.9g vs %s=%.9g (tol %.3g)\n", __FILE__,    \
                   __LINE__, #a, a_, #b, b_, (double)(tol));                    \
        }                                                                      \
    } while (0)

typedef struct {
    const char *name;
    void (*fn)(void);
} TestCase;

static int run_named(const TestCase *cases, size_t n, int argc, char **argv)
{
    int ran = 0;
    for (size_t i = 0; i < n; ++i) {
        if (argc < 2 || strcmp(argv[1], cases[i].name) == 0) {
            cases[i].fn();
            ran++;
        }
    }
    if (ran == 0) {
        printf("no such scenario\n");
        return 2;
    }
    printf("%d checks, %d failures\n", g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}

#endif
