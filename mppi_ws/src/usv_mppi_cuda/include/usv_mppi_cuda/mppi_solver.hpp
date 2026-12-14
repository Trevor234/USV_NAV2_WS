#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "usv_mppi_cuda/mppi_types.hpp"

namespace usv_mppi_cuda
{
// Compute segment geometry after filling points and goal.
void preparePath(ReferencePath & path);
MotionModel parseMotionModel(const std::string & value);
const char * motionModelName(MotionModel model);
bool cudaAvailable();

class MppiSolver
{
public:
  virtual ~MppiSolver() = default;
  MppiSolver(const MppiSolver &) = delete;
  MppiSolver & operator=(const MppiSolver &) = delete;

  const Settings & settings() const {return settings_;}
  virtual const char * backend() const = 0;

  // Optional noise is a time-major tensor of [time_steps][batch_size] Control
  // values in control units, already scaled and correlated by the caller.
  Solution solve(const Problem & problem, const Control * noise = nullptr, std::size_t size = 0);
  void reset();
  const SampleScore * scores() const {return scores_.data();}
  const Control * controls() const {return selected_.data();}
  const State * trajectory() const {return trajectory_.data();}

protected:
  MppiSolver(Settings settings, int default_batch, std::size_t max_map_cells);
  // Update selected_ and fill scores_ for the current iteration.
  virtual void iterate(const Problem & problem, const Control * noise) = 0;
  void makeGuide(const Problem & p);

  Settings settings_;
  std::size_t max_map_cells_;
  std::vector<SampleScore> scores_;
  Control previous_;
  std::array<Control, max_time_steps> nominal_{}, guide_{}, selected_{};
  std::array<Control, max_time_steps> next_nominal_{};
  std::array<State, max_time_steps + 1> trajectory_{};
};

std::unique_ptr<MppiSolver> makeSolver(
  Settings settings, const std::string & backend, std::size_t max_map_cells);

}  // namespace usv_mppi_cuda
