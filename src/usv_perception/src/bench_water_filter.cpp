#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>

#include "nlohmann/json.hpp"
#include "usv_perception/water_cloud_filter_backend.hpp"

int main(int argc, char ** argv)
{
  using namespace usv_perception;
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "bench_water_filter [--points 100000] [--iters 200] "
      "[--backend auto|cuda|cpu] [--json-out path]\n";
    return 0;
  }
  try {
    int count = 100000, iterations = 200;
    constexpr int warmup = 20;
    std::string backend = "auto", json_path;
    const auto integer = [](const std::string & value) {
        std::size_t parsed = 0;
        const auto number = std::stoi(value, &parsed);
        if (parsed != value.size()) {throw std::invalid_argument("Invalid integer: " + value);}
        return number;
      };
    for (int i = 1; i < argc; i += 2) {
      const std::string arg = argv[i];
      if (i + 1 >= argc) {throw std::invalid_argument("Missing value for " + arg);}
      const std::string val = argv[i + 1];
      if (arg == "--points") {count = integer(val);}
      else if (arg == "--iters") {iterations = integer(val);}
      else if (arg == "--backend") {backend = val;}
      else if (arg == "--json-out") {json_path = val;}
      else {throw std::invalid_argument("Unknown option " + arg);}
    }
    if (count <= 0 || iterations <= 0) {throw std::invalid_argument("Non-positive count");}
    auto filter = makeWaterCloudFilter({}, backend, count, 720);
    std::mt19937 random(42);
    std::uniform_real_distribution<float> xy(-32.0f, 32.0f), z(-1.0f, 1.0f);
    std::vector<Point3> points(count), output;
    for (auto & p : points) {p = {xy(random), xy(random), z(random)};}
    output.reserve(points.size());
    sensor_msgs::msg::LaserScan scan;
    std::vector<double> ms;
    ms.reserve(iterations);
    for (int i = -warmup; i < iterations; ++i) {
      const auto start = std::chrono::steady_clock::now();
      filter->filterAndScan(points, {0.3f, 0.0f, 0.6f}, output, scan);
      const auto elapsed = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
      if (i >= 0) {ms.push_back(elapsed);}
    }
    std::sort(ms.begin(), ms.end());
    const auto percentile = [&](double p) {return ms[std::ceil(p * ms.size()) - 1];};
    const nlohmann::json result{
      {"backend", filter->backend()}, {"points", count}, {"survivors", output.size()},
      {"scan_bins", scan.ranges.size()}, {"iters", iterations}, {"warmup", warmup},
      {"mean_ms", std::accumulate(ms.begin(), ms.end(), 0.0) / ms.size()},
      {"p50_ms", percentile(0.5)}, {"p95_ms", percentile(0.95)}, {"p99_ms", percentile(0.99)}};
    std::cout << result.dump(2) << '\n';
    if (!json_path.empty()) {
      std::ofstream file(json_path);
      if (!(file << result.dump(2) << '\n')) {throw std::runtime_error("Cannot write " + json_path);}
    }
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "bench_water_filter: " << e.what() << '\n';
    return 1;
  }
}
