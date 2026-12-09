#include <mujoco/mujoco.h>

#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fprintf(stderr, "Usage: step_simulate MODEL.xml\n");
    return 2;
  }
  char error[1024]{};
  const std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model) {
    std::fprintf(stderr, "%s\n", error);
    return 1;
  }
  const std::unique_ptr<mjData, decltype(&mj_deleteData)> data(
      mj_makeData(model.get()), mj_deleteData);
  if (!data) return 1;

  using Clock = std::chrono::steady_clock;
  const auto step = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(model->opt.timestep));
  auto deadline = Clock::now();
  while (true) {
    const double previous_time = data->time;
    mj_step(model.get(), data.get());
    if (data->time <= previous_time) {
      std::fprintf(stderr, "MuJoCo time reset during stepping\n");
      return 1;
    }
    deadline += step;
    std::this_thread::sleep_until(deadline);
  }
}
