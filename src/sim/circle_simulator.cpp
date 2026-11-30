#include "fusion/sim/circle_simulator.hpp"

#include <cmath>
#include <random>

namespace fusion {

std::vector<SimStep> simulate_circle(const CircleConfig& config) {
  const double omega = config.speed / config.radius;
  const int num_steps = static_cast<int>(std::round(config.duration / config.dt)) + 1;
  std::mt19937 rng(config.seed);
  std::normal_distribution<double> noise(0.0, config.gnss_std);
  std::normal_distribution<double> noise_range(0.0, config.range_std);
  std::vector<SimStep> steps;
  steps.reserve(static_cast<std::size_t>(num_steps));
  for (int i = 0; i < num_steps; i++) {
    SimStep temp_step;
    const double t = i * config.dt;
    temp_step.t = t;
    temp_step.true_x = config.radius * std::cos(omega * t);
    temp_step.true_y = config.radius * std::sin(omega * t);
    temp_step.true_vx = -config.speed * std::sin(omega * t);
    temp_step.true_vy = config.speed * std::cos(omega * t);
    if(i % config.gnss_every_n_steps == 0) {
      const double n1 = noise(rng);
      const double n2 = noise(rng);
      temp_step.gnss = GnssFix{temp_step.true_x + n1, temp_step.true_y + n2};

      if (!config.beacons.empty()) {
        std::vector<double> ranges;
        ranges.reserve(config.beacons.size());
        for (std::size_t j = 0; j < config.beacons.size(); ++j) {
          const Beacon& b = config.beacons[j];
          const double n3 = noise_range(rng);
          ranges.push_back(std::hypot((temp_step.true_x - b.x), (temp_step.true_y - b.y)) + n3);
        }
        temp_step.ranges = ranges;
      }
    }
    steps.push_back(temp_step);
  }
  return steps;
}

}  // namespace fusion
