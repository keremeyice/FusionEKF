#include "fusion/models/range_2d.hpp"

#include <cmath>

namespace fusion {
constexpr double kMinRange = 1e-10;  // [m] avoid dividing by ~0

Eigen::VectorXd predicted_ranges(const Eigen::VectorXd& state,
                                 const std::vector<Beacon>& beacons) {
  Eigen::VectorXd ranges = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(beacons.size()));
  for (std::size_t i = 0; i < beacons.size(); ++i) {
    const Beacon& b = beacons[i];
    const Eigen::Index eigen_ind = static_cast<Eigen::Index>(i);
    ranges(eigen_ind) = std::hypot((state(0) - b.x), (state(1) - b.y));
  }
  return ranges;
}

Eigen::MatrixXd range_jacobian(const Eigen::VectorXd& state,
                               const std::vector<Beacon>& beacons) {
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(beacons.size()), 4);
  for (std::size_t i = 0; i < beacons.size(); ++i) {
    const Beacon& b = beacons[i];
    const Eigen::Index eigen_ind = static_cast<Eigen::Index>(i);
    const double dx = state(0) - b.x;
    const double dy = state(1) - b.y;
    const double range = std::hypot(dx, dy);
    if (range > kMinRange){
      H(eigen_ind, 0) = dx / range;
      H(eigen_ind, 1) = dy / range;
    }
  }
  return H;
}

}  // namespace fusion
