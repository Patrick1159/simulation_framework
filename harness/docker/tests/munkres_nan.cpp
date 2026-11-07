// Failing test for F1: Munkres must terminate on a cost matrix containing NaN (it does not).
#include <munkres/munkres.h>
#include <cmath>
#include <cstdio>
#include <future>
int main() {
  Matrix<double> M(2, 2);
  M(0, 0) = 0.3; M(0, 1) = 700000.0; M(1, 0) = std::nan(""); M(1, 1) = std::nan("");  // tracker 1 has NaN state
  auto fut = std::async(std::launch::async, [M]() mutable { Munkres<double> mk; mk.solve(M); return 0; });
  bool hang = fut.wait_for(std::chrono::seconds(3)) == std::future_status::timeout;
  std::printf(hang ? "FAIL: Munkres hangs on NaN input\n" : "PASS: terminates\n"); std::fflush(stdout);
  std::_Exit(hang ? 1 : 0);
}
