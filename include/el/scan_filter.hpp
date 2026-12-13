#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace el {
// Smooth the estimated centre on a fixed time scale. A partial face
// constrains the centre less than a full face. Multiple fragments of the
// same scan must not count as independent observations. Raw occupied
// cells remain in the live map regardless of this planning estimate.
// box_center_gain 함수는 KN_Yeon 담당 (Git 이력 기준)
inline float box_center_gain(double elapsed,float width,float side){
  if(!(elapsed>0 && width>=0 && side>0))return 0.f;
  const float coverage=std::clamp(width/(.65f*side),0.f,1.f);
  const float samples=std::min(2.f,float(elapsed/.025))*(.5f+.5f*coverage);
  return 1.f-std::pow(.72f,samples);
}

// Reduce range noise before decimation. Only pair beams on the same surface.
// Keep missing rays and depth edges as measured so a thin obstacle cannot
// disappear into an average with the background.
// surface_range 함수는 KN_Yeon 담당 (Git 이력 기준)
template<class Ranges>
float surface_range(const Ranges& r, size_t i, float low, float high) {
  const float center = r[i];
  if (!(center > low && center < high)) return center;
  float sum = center;
  int samples = 1;
  for (size_t j = 1; j <= 2 && i >= j && i + j < r.size(); ++j) {
    const float a = r[i-j], b = r[i+j];
    if (!(a > low && b > low && a < high && b < high) ||
        std::max(std::abs(center-a), std::abs(center-b)) > .085f) break;
    sum += a + b;
    samples += 2;
  }
  return sum / samples;
}
} // namespace el
