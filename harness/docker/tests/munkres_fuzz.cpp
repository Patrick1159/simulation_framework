// Fuzz the vendored Munkres with coarse-matcher-like cost matrices; report the first one that does not terminate.
#include <munkres/munkres.h>
#include <chrono>
#include <cstdio>
#include <random>
#include <thread>
#include <atomic>
#include <future>
int main() {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  for (int trial = 0; trial < 200000; ++trial) {
    int n = 1 + rng() % 6, m = 1 + rng() % 6;
    Matrix<double> M(n, m);
    for (int i = 0; i < n; ++i)
      for (int j = 0; j < m; ++j) {
        // mode A: continuous; mode B: quantized values with exact zeros and ties (static objects: dist 0, IoU 1)
        static const double Q[] = {0.0, 0.0, 0.25, 0.5, 0.7 * 999999.0, 0.7 * 999999.0 + 0.5, 0.7 * 999999.0 + 2.0};
        if (trial % 2 == 0) {
          double iou_cost = (u(rng) < 0.6) ? 999999.0 : 1.0 - u(rng);
          M(i, j) = 0.7 * iou_cost + 0.5 * (5.0 * u(rng));
        } else {
          M(i, j) = Q[rng() % 7];
        }
      }
    Matrix<double> copy = M;
    auto fut = std::async(std::launch::async, [copy]() mutable { Munkres<double> mk; mk.solve(copy); return 0; });
    if (fut.wait_for(std::chrono::milliseconds(500)) == std::future_status::timeout) {
      std::printf("HANG trial=%d size=%dx%d\n", trial, n, m);
      for (int i = 0; i < n; ++i) { for (int j = 0; j < m; ++j) std::printf("%.17g ", M(i, j)); std::printf("\n"); }
      std::fflush(stdout); std::_Exit(1);
    }
  }
  std::printf("no hang in 200000 trials\n"); return 0;
}
