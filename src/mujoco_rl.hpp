#pragma once

#include <mujoco/mujoco.h>
#include <simulate/glfw_adapter.h>
#include <simulate/simulate.h>
#include <simulate/array_safety.h>

#include <time.h>
#include <string>
#include <thread>
#include <optional>
#include <vector>

inline void sleep_seconds(double duration)
{
  timespec ts{(__time_t)duration, (__syscall_slong_t)(duration * 1000000000) % 1000000000};

  while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &ts) == EINTR);
}

inline double get_monotonic_time()
{
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);

  return (double)ts.tv_sec + (double)ts.tv_nsec*1e-9;
}

namespace mj  = ::mujoco;
namespace mju = ::mujoco::sample_util;

struct actuator
{
  std::string name;

  int aid, jid, ctrl_adr;
};

class Mujoco_RL
{
public:
  bool start(const std::string& file_path, const std::string& plugin_dir, const std::vector<std::string>& actuator_names);
  bool frame(double dt);
  ~Mujoco_RL();

  void write_actuators(const std::vector<double>& ctrl_values);
  std::vector<double> read_actuators();

private:
  std::thread gui_thread;
  mjvCamera cam; mjvOption opt; mjvPerturb pert;

  mjModel* m = nullptr;
  mjData*  d = nullptr;

  bool did_init = false;
  double syncCPU = 0.0;
  mjtNum syncSim = 0;
  int last_run = -1;
  mjtNum last_time = 0;

  std::unique_ptr<mj::Simulate> sim;

  std::atomic<bool> sim_created{false};
  std::optional<std::string> plugin_dir_optional = std::nullopt;

  double last_update_time = 0;

  const double syncMisalign       = 0.1;  // maximum mis-alignment before re-sync (simulation seconds)
  const double simRefreshFraction = 0.7;  // fraction of refresh available for simulation

  const char* Diverged(int disableflags, const mjData* d);

  void sim_thread_func();

  std::vector<actuator> actuators;
};