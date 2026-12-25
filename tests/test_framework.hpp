// SPDX-License-Identifier: MIT
// Copyright (c) 2026 ArakiW
#pragma once

#include <cmath>
#include <cstdio>

namespace test {

inline int& failures() {
    static int count = 0;
    return count;
}

inline int& checks() {
    static int count = 0;
    return count;
}

inline void expect(bool cond, const char* expr, const char* file, int line) {
    ++checks();
    if (!cond) {
        ++failures();
        std::fprintf(stderr, "FAIL %s:%d: %s\n", file, line, expr);
    }
}

inline void expect_near(double a, double b, double tol, const char* expr_a, const char* expr_b,
                        const char* file, int line) {
    ++checks();
    if (!std::isfinite(a) || !std::isfinite(b) || std::fabs(a - b) > tol) {
        ++failures();
        std::fprintf(stderr, "FAIL %s:%d: |(%s)=%.9g - (%s)=%.9g| > %.9g\n",
                     file, line, expr_a, a, expr_b, b, tol);
    }
}

inline int report() {
    if (failures() == 0) {
        std::printf("PASS (%d checks)\n", checks());
        return 0;
    }
    std::fprintf(stderr, "FAILED (%d/%d checks failed)\n", failures(), checks());
    return 1;
}

} // namespace test

#define EXPECT(expr) ::test::expect(static_cast<bool>(expr), #expr, __FILE__, __LINE__)
#define EXPECT_NEAR(a, b, tol) ::test::expect_near(double(a), double(b), double(tol), #a, #b, __FILE__, __LINE__)
#define RUN(fn) do { fn(); } while (0)
