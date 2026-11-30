#pragma once
// ---------------------------------------------------------------------------
// fusion/models/range_2d.hpp -- range (distance) measurements to beacons at
// known positions in the plane.
//
// This is a 2D version of a GNSS pseudorange: a satellite is a "beacon" whose
// position we know, and the receiver measures its distance to it. (A real
// pseudorange also contains the receiver clock bias; that comes next.)
//
// The measurement is NONLINEAR in the state (a square root), so the filter
// needs the Jacobian: this is what makes it an EKF.
//
// State order: [x, y, vx, vy]
// ---------------------------------------------------------------------------
#include <vector>

#include <Eigen/Dense>

namespace fusion {

/// A beacon (or "satellite") at a known position [m].
struct Beacon {
  double x = 0.0;
  double y = 0.0;
};

/// h(x): the distance from the state's position to each beacon.
/// Returns a vector with one entry per beacon, in the same order:
///   r_i = sqrt((x − b_i.x)² + (y − b_i.y)²)
Eigen::VectorXd predicted_ranges(const Eigen::VectorXd& state, const std::vector<Beacon>& beacons);

/// H = ∂h/∂x: the Jacobian of predicted_ranges, one row per beacon (N x 4).
/// Row i:
///   [ (x − b_i.x) / r_i,   (y − b_i.y) / r_i,   0,   0 ]
/// i.e. the unit vector pointing FROM the beacon TO the receiver. Range does
/// not depend on velocity, so the last two columns are zero.
/// If the receiver sits exactly on a beacon (r_i == 0), that row is all zeros.
Eigen::MatrixXd range_jacobian(const Eigen::VectorXd& state, const std::vector<Beacon>& beacons);

}  // namespace fusion
