// beacons_2d_demo: the same car driving in a circle, but now the filter does
// NOT use GNSS positions. Instead it measures its DISTANCE to beacons at known
// positions (a 2D version of GNSS satellites) and runs an EKF.
//
// Run:   ./build/debug/apps/beacons_2d_demo [output.csv] [num_beacons 1..4] [accel_std]
// Plot:  python3 tools/plot_car_2d.py beacons_2d.csv
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "fusion/filter/kalman_filter.hpp"
#include "fusion/io/results_csv.hpp"
#include "fusion/models/constant_velocity_2d.hpp"
#include "fusion/models/range_2d.hpp"
#include "fusion/sim/circle_simulator.hpp"

int main(int argc, char** argv) {
  const std::string output_path = (argc > 1) ? argv[1] : "beacons_2d.csv";
  const int num_beacons = (argc > 2) ? std::clamp(std::stoi(argv[2]), 1, 4) : 4;
  const double accel_std = (argc > 3) ? std::stod(argv[3]) : 3.0;

  // Four beacons around the circle (the car drives a 100 m circle around the origin).
  const std::vector<fusion::Beacon> all_beacons = {
      {-150.0, -150.0}, {150.0, -150.0}, {150.0, 150.0}, {-150.0, 150.0}};
  const std::vector<fusion::Beacon> beacons(all_beacons.begin(), all_beacons.begin() + num_beacons);

  const fusion::CircleConfig config{.beacons = beacons, .range_std = 1.0};
  const std::vector<fusion::SimStep> steps = fusion::simulate_circle(config);

  // Start at the origin (we don't know where the car is), standing still, very unsure.
  const Eigen::Vector4d p0_diagonal(100.0 * 100.0, 100.0 * 100.0, 100.0, 100.0);
  fusion::KalmanFilter kf(Eigen::Vector4d::Zero(), p0_diagonal.asDiagonal());

  const Eigen::MatrixXd F = fusion::constant_velocity_2d_F(config.dt);
  const Eigen::MatrixXd Q = fusion::constant_velocity_2d_Q(config.dt, accel_std);
  const Eigen::MatrixXd R =
      Eigen::MatrixXd::Identity(num_beacons, num_beacons) * (config.range_std * config.range_std);

  std::vector<fusion::ResultRow> rows;
  rows.reserve(steps.size());
  double sq_error_at_updates = 0.0;
  double sq_error_all = 0.0;
  int num_updates = 0;
  int num_all = 0;
  const double skip_first_seconds = 10.0;  // let the filter converge before scoring it

  for (const fusion::SimStep& step : steps) {
    if (step.t > 0.0) {
      kf.predict(F, Q);
    }

    if (step.ranges) {
      // --- the EKF update -------------------------------------------------
      const Eigen::VectorXd z = Eigen::Map<const Eigen::VectorXd>(
          step.ranges->data(), static_cast<Eigen::Index>(step.ranges->size()));
      const Eigen::VectorXd y = z - fusion::predicted_ranges(kf.state(), beacons);  // z − h(x)
      const Eigen::MatrixXd H = fusion::range_jacobian(kf.state(), beacons);        // ∂h/∂x
      kf.update_with_innovation(y, H, R);
    }

    const Eigen::VectorXd& x = kf.state();
    const Eigen::MatrixXd& P = kf.covariance();
    fusion::ResultRow row;
    row.t = step.t;
    row.true_x = step.true_x;
    row.true_y = step.true_y;
    row.est_x = x(0);
    row.est_y = x(1);
    row.est_vx = x(2);
    row.est_vy = x(3);
    row.sigma_x = std::sqrt(P(0, 0));
    row.sigma_y = std::sqrt(P(1, 1));
    rows.push_back(row);

    if (step.t >= skip_first_seconds) {
      const double e = std::pow(x(0) - step.true_x, 2) + std::pow(x(1) - step.true_y, 2);
      sq_error_all += e;
      ++num_all;
      if (step.ranges) {
        sq_error_at_updates += e;
        ++num_updates;
      }
    }
  }

  if (!fusion::write_results_csv(output_path, rows)) {
    std::fprintf(stderr, "Could not write %s\n", output_path.c_str());
    return 1;
  }

  std::printf("beacons          : %d   (range noise %.1f m)\n", num_beacons, config.range_std);
  std::printf("accel_std        : %.2f m/s²\n", accel_std);
  std::printf("RMSE at updates  : %.2f m   (after t = %.0f s)\n",
              std::sqrt(sq_error_at_updates / num_updates), skip_first_seconds);
  std::printf("RMSE all steps   : %.2f m\n", std::sqrt(sq_error_all / num_all));
  std::printf("final σx, σy     : %.2f m, %.2f m\n", rows.back().sigma_x, rows.back().sigma_y);
  std::printf("Wrote %s\n", output_path.c_str());
  return 0;
}
