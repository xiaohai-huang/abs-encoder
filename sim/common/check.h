/**
 * @file check.h
 * @brief Minimal check-based test scaffold shared by the PC test binaries.
 *
 * Each test binary is a single translation unit, so the counters live in
 * function-local statics; main() ends with `return SimCheck::Report();`.
 */
#ifndef SIM_COMMON_CHECK_H
#define SIM_COMMON_CHECK_H

#include <cstdio>

namespace SimCheck
{
inline int& Total()
{
    static int value = 0;
    return value;
}

inline int& Failed()
{
    static int value = 0;
    return value;
}

/** Print the summary and return the process exit code. */
inline int Report()
{
    std::printf("%d/%d checks passed\n", Total() - Failed(), Total());
    return Failed() != 0 ? 1 : 0;
}
} // namespace SimCheck

#define CHECK(cond)                                                          \
    do                                                                       \
    {                                                                        \
        SimCheck::Total()++;                                                 \
        if (!(cond))                                                         \
        {                                                                    \
            SimCheck::Failed()++;                                            \
            std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
        }                                                                    \
    } while (0)

#endif /* SIM_COMMON_CHECK_H */
