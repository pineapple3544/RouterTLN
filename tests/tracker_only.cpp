#include "el/path_residual.hpp"
#include "el/policy.hpp"

#include <stdexcept>

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main() {
  // A tracker-only build must reject a request for neural inference. It
  // must never silently emit an untrained command instead.
  using namespace el;
  scenario::PathResidual empty("");
  if (empty.enabled()) return 1;
  try {
    scenario::PathResidual named("weights.pt");
    return 2;
  } catch (const std::invalid_argument&) {}
  try {
    Policy race("race.pt");
    return 3;
  } catch (const std::invalid_argument&) {}
  return 0;
}
