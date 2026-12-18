#ifndef TESTS_CHECK_HPP_
#define TESTS_CHECK_HPP_

// Minimal checks for the host-only tests: CHECK records a failure and goes on; main returns test_result().

#include <cstdio>

namespace test {

inline int& failures() {
    static int n = 0;
    return n;
}

inline int& checks() {
    static int n = 0;
    return n;
}

inline int result(const char* name) {
    std::printf("%s: %d checks, %d failed\n", name, checks(), failures());
    return failures() == 0 ? 0 : 1;
}

} // namespace test

#define CHECK(cond)                                                                    \
    do {                                                                               \
        ++test::checks();                                                              \
        if (!(cond)) {                                                                 \
            ++test::failures();                                                        \
            std::printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                              \
    } while (0)

#define CHECK_EQ(a, b)                                                                 \
    do {                                                                               \
        ++test::checks();                                                              \
        const auto va_ = (a);                                                          \
        const auto vb_ = (b);                                                          \
        if (!(va_ == vb_)) {                                                           \
            ++test::failures();                                                        \
            std::printf("%s:%d: CHECK_EQ failed: %s == %s (%lld vs %lld)\n", __FILE__,  \
                        __LINE__, #a, #b, static_cast<long long>(va_),                 \
                        static_cast<long long>(vb_));                                  \
        }                                                                              \
    } while (0)

#endif // TESTS_CHECK_HPP_
