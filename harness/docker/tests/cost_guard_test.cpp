// Standalone test (no ROS, no gtest) for umap::match_utils::sanitizeCostMatrix / allFinite
// and for Munkres termination on the sanitized matrix.
// Build: g++ -O2 -std=c++14 -pthread -I<DOA>/src/umap/include -I/usr/include/eigen3 cost_guard_test.cpp -o cost_guard_test
#include <umap/cost_guard.h>
#include <munkres/munkres.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <limits>

static int g_fail = 0;
#define CHECK(c, msg) do { if (!(c)) { std::printf("FAIL: %s (%s:%d)\n", msg, __FILE__, __LINE__); ++g_fail; } } while (0)

// Run Munkres on `m` with a 3 s timeout. Returns true if it terminated.
static bool munkresTerminates(const Eigen::MatrixXd& m) {
    Matrix<double> M(m.rows(), m.cols());
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j) M(i, j) = m(i, j);
    auto fut = std::async(std::launch::async, [M]() mutable { Munkres<double> mk; mk.solve(M); return 0; });
    return fut.wait_for(std::chrono::seconds(3)) != std::future_status::timeout;
}

int main() {
    using umap::match_utils::sanitizeCostMatrix;
    using umap::match_utils::kCostGate;
    const double nan = std::nan("");
    const double inf = std::numeric_limits<double>::infinity();

    // 1. Finite matrix is untouched.
    {
        Eigen::MatrixXd m(2, 2); m << 0.3, 0.7, 0.5, 0.1;
        Eigen::MatrixXd c = m;
        CHECK(sanitizeCostMatrix(c) == 0, "finite matrix: 0 replaced");
        CHECK(c == m, "finite matrix unchanged");
    }

    // 2. NaN / +-inf become gate (the exact case from the hang: a NaN tracker row).
    Eigen::MatrixXd bad(2, 3);
    bad << 0.3, 700000.0, 0.2,
           nan, nan, inf;
    {
        Eigen::MatrixXd c = bad;
        const int n = sanitizeCostMatrix(c);
        CHECK(n == 3, "3 non-finite entries replaced");
        CHECK(c(1, 0) == kCostGate && c(1, 1) == kCostGate && c(1, 2) == kCostGate, "replaced by gate");
        CHECK(c(0, 0) == 0.3 && c(0, 1) == 700000.0 && c(0, 2) == 0.2, "finite entries preserved");
        CHECK(kCostGate == 999999.0, "gate value matches the matchers' 999999");
        CHECK(sanitizeCostMatrix(c) == 0, "idempotent");
    }
    {
        Eigen::MatrixXd c(1, 2); c << -inf, 1.0;
        CHECK(sanitizeCostMatrix(c, 123.0) == 1 && c(0, 0) == 123.0, "custom gate; -inf replaced");
    }
    {
        Eigen::MatrixXd empty(0, 0);
        CHECK(sanitizeCostMatrix(empty) == 0, "empty matrix ok");
    }

    // 3. allFinite
    {
        Eigen::Vector3d ok(1, 2, 3), bad1(1, nan, 3), bad2(inf, 0, 0);
        CHECK(umap::match_utils::allFinite(ok), "allFinite true");
        CHECK(!umap::match_utils::allFinite(bad1) && !umap::match_utils::allFinite(bad2), "allFinite false");
    }

    // 4. Munkres terminates on the sanitized matrix and gives a sensible assignment.
    {
        Eigen::MatrixXd c = bad;
        sanitizeCostMatrix(c);
        if (!munkresTerminates(c)) {
            std::printf("FAIL: Munkres hangs on sanitized matrix\n");
            std::fflush(stdout);
            std::_Exit(1);
        }
        // Also check the assignment: Munkres leaves 0 in the chosen cells.
        Matrix<double> M(c.rows(), c.cols());
        for (int i = 0; i < c.rows(); ++i) for (int j = 0; j < c.cols(); ++j) M(i, j) = c(i, j);
        Munkres<double> mk; mk.solve(M);
        CHECK(M(0, 0) == 0 || M(0, 2) == 0, "tracker 0 gets a finite-cost detection");
    }

    // 5. Square NaN case from munkres_nan.cpp, sanitized: terminates.
    {
        Eigen::MatrixXd c(2, 2); c << 0.3, 700000.0, nan, nan;
        sanitizeCostMatrix(c);
        CHECK(munkresTerminates(c), "Munkres terminates on sanitized 2x2");
    }

    std::printf(g_fail ? "FAIL: %d check(s) failed\n" : "PASS: cost_guard_test\n", g_fail);
    std::fflush(stdout);
    std::_Exit(g_fail ? 1 : 0);
}
