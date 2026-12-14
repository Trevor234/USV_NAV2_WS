#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "nlohmann/json.hpp"
#include "usv_mppi_cuda/mppi_solver.hpp"

int main(int argc, char ** argv)
{
  using namespace usv_mppi_cuda;
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "bench_mppi_cuda [--batch-sizes 1024,2048,4096,8192] [--time-steps 40] "
      "[--iters 200] [--warmup 20] [--model lag_diffdrive|fossen_3dof] "
      "[--backend auto|cuda|cpu] [--json-out path]\n";
    return 0;
  }
  try {
    Settings c;
    int iterations = 200, warmup = 20;
    std::string requested = "auto", json_path, batches = "1024,2048,4096,8192";
    const auto integer = [](const std::string & value) {
        std::size_t parsed = 0;
        const auto number = std::stoi(value, &parsed);
        if (parsed != value.size()) {throw std::invalid_argument("Invalid integer: " + value);}
        return number;
      };
    for (int i = 1; i < argc; i += 2) {
      const std::string arg = argv[i];
      if (i + 1 >= argc) {throw std::invalid_argument("Missing value for " + arg);}
      const std::string value = argv[i + 1];
      if (arg == "--batch-sizes") {batches = value;}
      else if (arg == "--time-steps") {c.time_steps = integer(value);}
      else if (arg == "--iters") {iterations = integer(value);}
      else if (arg == "--warmup") {warmup = integer(value);}
      else if (arg == "--model") {c.model = parseMotionModel(value);}
      else if (arg == "--backend") {requested = value;}
      else if (arg == "--json-out") {json_path = value;}
      else {throw std::invalid_argument("Unknown option " + arg);}
    }
    if (iterations <= 0 || warmup < 0 || batches.empty() || batches.back() == ',') {
      throw std::invalid_argument("Invalid iteration counts or batch sizes");
    }
    if (c.model == MotionModel::fossen_3dof) {c.noise_std = {2.5f, 2.5f};}
    std::vector<unsigned char> map(200 * 200);
    Problem p;
    p.map = {map.data(), 200, 200, -15.0f, -15.0f, 1.0f / 0.15f};
    p.state.u = 0.5f;
    p.path.size = 33;
    for (int i = 0; i < p.path.size; ++i) {p.path.points[i].x = 0.25f * i;}
    p.path.goal.x = 8.0f;
    preparePath(p.path);

    nlohmann::json output = nlohmann::json::array();
    std::istringstream sizes(batches);
    for (std::string size; std::getline(sizes, size, ',');) {
      c.batch_size = integer(size);
      auto solver = makeSolver(c, requested, map.size());
      std::vector<double> ms;
      ms.reserve(iterations);
      for (int i = -warmup; i < iterations; ++i) {
        const auto start = std::chrono::steady_clock::now();
        const auto result = solver->solve(p);
        const auto elapsed = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count();
        if (!result.valid) {throw std::runtime_error("Benchmark rollout was invalid");}
        if (i >= 0) {ms.push_back(elapsed);}
      }
      std::sort(ms.begin(), ms.end());
      const auto percentile = [&](double p) {return ms[std::ceil(p * ms.size()) - 1];};
      output.push_back({
        {"backend", solver->backend()}, {"motion_model", motionModelName(c.model)},
        {"batch_size", solver->settings().batch_size}, {"time_steps", c.time_steps},
        {"iters", iterations}, {"warmup", warmup},
        {"mean_ms", std::accumulate(ms.begin(), ms.end(), 0.0) / ms.size()},
        {"p50_ms", percentile(0.5)}, {"p95_ms", percentile(0.95)}, {"p99_ms", percentile(0.99)}});
    }
    std::cout << output.dump(2) << '\n';
    if (!json_path.empty()) {
      std::ofstream file(json_path);
      if (!(file << output.dump(2) << '\n')) {throw std::runtime_error("Cannot write " + json_path);}
    }
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "bench_mppi_cuda: " << e.what() << '\n';
    return 1;
  }
}
