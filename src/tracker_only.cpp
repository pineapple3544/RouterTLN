// The course image only needs geometric tracking and the CUDA path
// search. Keep other builds' interfaces, but reject neural configurations
// explicitly instead of requiring LibTorch at launch.
#include "el/path_residual.hpp"
#include "el/policy.hpp"

#include <stdexcept>

namespace el {
struct Policy::Impl {};
// Policy::Policy 함수는 KN_Yeon 담당 (Git 이력 기준)
Policy::Policy(const std::string&, InferenceDevice) {
  throw std::invalid_argument("TLN is unavailable in the tracker-only build");
}
Policy::~Policy() = default;
// Policy::uses_corridor 함수는 KN_Yeon 담당 (Git 이력 기준)
bool Policy::uses_corridor() const { return false; }
// Policy::is_unified 함수는 KN_Yeon 담당 (Git 이력 기준)
bool Policy::is_unified() const { return false; }
// Policy::infer 함수는 KN_Yeon 담당 (Git 이력 기준)
Control Policy::infer(const Observation&, ControlTiming*) {
  throw std::logic_error("tracker-only build cannot infer TLN controls");
}

namespace scenario {
struct PathResidual::Impl {};
// PathResidual::PathResidual 함수는 KN_Yeon 담당 (Git 이력 기준)
PathResidual::PathResidual(const std::string& weights) {
  if (!weights.empty())
    throw std::invalid_argument("path residual is unavailable in the tracker-only build");
}
PathResidual::~PathResidual() = default;
// PathResidual::predict 함수는 KN_Yeon 담당 (Git 이력 기준)
bool PathResidual::predict(const PathFeatures&, std::array<float, 4>&, bool&) const {
  throw std::logic_error("tracker-only build cannot infer a path residual");
}
}  // namespace scenario
}  // namespace el
