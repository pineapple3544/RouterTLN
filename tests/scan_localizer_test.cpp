#include "el/scan_localizer.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <random>

using namespace el;

// require 함수는 KN_Yeon 담당 (Git 이력 기준)
void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

// steering_delay 함수는 KN_Yeon 담당 (Git 이력 기준)
void steering_delay() {
  SteeringDelay actuator;
  auto close=[](float a,float b){return fabsf(a-b)<1.e-6f;};
  float wheel=actuator.advance(0,.4f,.010);
  require(close(wheel,0),"steering delay first observation");
  wheel=actuator.advance(wheel,-.4f,.010);
  require(close(wheel,0),"second command still in flight");
  wheel=actuator.advance(wheel,0,.010);
  require(close(wheel,.032f),"first target applied after delay");
  wheel=actuator.advance(wheel,0,.010);
  require(close(wheel,0),"delayed steering reversal");
  actuator.reset();
  wheel=actuator.advance(0,.3f,.008);
  wheel=actuator.advance(wheel,-.3f,.017);
  require(close(wheel,.016f),"fractional delay across uneven timestamps");
  wheel=actuator.advance(wheel,-.3f,.010);
  require(close(wheel,.0032f),"integrate both targets within one interval");
  actuator.reset();
  wheel=actuator.advance(0,.4f,.025);
  require(close(wheel,.016f),"25 ms steering response");
  wheel=actuator.advance(wheel,-.4f,.025);
  require(close(wheel,.064f),"25 ms reversal");
}

// synthesize 함수는 KN_Yeon 담당 (Git 이력 기준)
Scan synthesize(const Memory& walls, const State& truth, float noise, std::mt19937& random) {
  Scan scan;
  scan.range_max = 18;
  std::normal_distribution<float> measurement_noise(0, noise);
  const float x = truth.x + .27f * cosf(truth.yaw);
  const float y = truth.y + .27f * sinf(truth.yaw);
  for (int b = 0; b < beams; ++b) {
    float angle = truth.yaw + scan.angle_min + b * (scan.angle_max-scan.angle_min)/(beams-1);
    float dx = cosf(angle), dy = sinf(angle), r = .01f;
    while (r < scan.range_max && !walls.at(x + r*dx, y + r*dy)) r += .01f;
    scan.ranges[b] = clamp(r + measurement_noise(random), .05f, scan.range_max);
    scan.valid[b] = 1;
  }
  return scan;
}

// synthetic 함수는 KN_Yeon 담당 (Git 이력 기준)
void synthetic(const Track& track, const Memory& walls, bool verify_motion) {
  std::mt19937 random(1543);
  ScanLocalizer estimator(walls, verify_motion);
  require(!estimator.update(Scan{}, track, {}).has_value(), "empty scan accepted");
  for (int k = 0; k < 4; ++k) {
    estimator.reset();
    const auto& w = track.points[(2*k+1)*track.points.size()/8];
    State truth{w.x, w.y, wrap(w.yaw + (k%2 ? pi : 0.f))};
    Scan sample = synthesize(walls, truth, .01f, random);
    sample.pose = {900.f, -800.f, 1.f, 9.f};
    const auto result = estimator.update(sample, track, {});
    require(result.has_value(), "failed to acquire cold pose");
    require(hypotf(result->x-truth.x, result->y-truth.y) < .12f, "position error");
    require(fabsf(wrap(result->yaw-truth.yaw)) < .06f, "heading error");
    sample.stamp = .151;
    require(!estimator.update(sample, track, {}).has_value(), "accepted 151 ms sensor gap");
    sample.stamp=.48;
    require(!estimator.register_after_gap(sample,track,{}),"long gap accepted");
    sample.stamp=.1527;
    if(!verify_motion){
      require(!estimator.register_after_gap(sample,track,{}),"unverified gap");
      continue;
    }
    Scan empty{};
    empty.stamp=sample.stamp;
    require(!estimator.register_after_gap(empty,track,{}),"empty gap scan");
    truth.x+=.055f*cosf(truth.yaw);truth.y+=.055f*sinf(truth.yaw);
    sample=synthesize(walls,truth,.01f,random);sample.stamp=.1527;
    require(estimator.register_after_gap(sample,track,{}),"fresh aligned scan not recovered");
    require(!estimator.update(sample,track,{}),"duplicate used as fresh scan");
    sample=synthesize(walls,truth,.01f,random);sample.stamp=.163;
    auto recovered=estimator.update(sample,track,{});
    require(recovered && hypotf(recovered->x-truth.x,recovered->y-truth.y)<.12f,
            "fresh post-gap verification");
  }
}

// replay 함수는 KN_Yeon 담당 (Git 이력 기준)
void replay(const Track& track, const Memory& walls, const char* filename) {
  ScanLocalizer estimator(walls);
  std::ifstream input(filename);
  require(bool(input), "cannot open replay");
  std::vector<float> xy, yaw, speed;
  Control previous{};
  for (std::string line; std::getline(input, line); ) {
    auto frame = nlohmann::json::parse(line);
    Scan scan;
    scan.range_max = 18;
    scan.stamp = frame.at("t");
    scan.ranges = frame.at("scan").get<decltype(scan.ranges)>();
    scan.explicit_angles = true;
    scan.pose = {1000.f, -2000.f, -2.f, 10.f};
    for (int i = 0; i < beams; ++i) {
      const int index = std::lround(double(i)*1079/(beams-1));
      scan.angles[i] = scan.angle_min + (scan.angle_max-scan.angle_min)*index/1079;
      scan.valid[i] = std::isfinite(scan.ranges[i]) && scan.ranges[i] > 0;
    }
    const auto pose = estimator.update(scan, track, previous);
    require(pose.has_value(), "lost pose during replay");
    const auto truth = frame.at("car").get<std::vector<float>>();
    xy.push_back(hypotf(pose->x-truth[0], pose->y-truth[1]));
    yaw.push_back(fabsf(wrap(pose->yaw-truth[2])));
    speed.push_back(fabsf(pose->v-truth[3]));
    previous = {frame.at("command").at(0), frame.at("command").at(1)};
  }
  require(!xy.empty(), "empty replay");
  auto p95 = [](std::vector<float>& data) {
    std::sort(data.begin(), data.end());
    return data[(data.size()-1)*95/100];
  };
  nlohmann::json report = {{"frames",xy.size()}, {"position_p95_m",p95(xy)},
                           {"heading_p95_rad",p95(yaw)}, {"speed_p95_mps",p95(speed)}};
  std::cout << report.dump() << '\n';
}

// main 함수는 KN_Yeon 담당 (Git 이력 기준)
int main(int argc, char** argv) {
  try {
    require(argc == 3 || argc == 4, "provide map YAML, waypoints and optional ticks file");
    steering_delay();
    Memory walls(argv[1]);
    Track track(argv[2]);
    if (argc == 4) replay(track, walls, argv[3]);
    else {
      synthetic(track, walls, false);
      synthetic(track, walls, true);
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
