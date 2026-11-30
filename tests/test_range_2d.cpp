#include "fusion/models/range_2d.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "fusion/filter/kalman_filter.hpp"
#include "fusion/models/constant_velocity_2d.hpp"

namespace fusion {
namespace {

// Numerical Jacobian by finite differences: nudge each state element by a
// tiny amount and see how much the output changes.
//   column j  ≈  (f(x + h·e_j) − f(x − h·e_j)) / (2h)
// `f` can be any function (or lambda) that takes a state and returns a vector.
template <typename Function>
Eigen::MatrixXd numerical_jacobian(Function f, const Eigen::VectorXd& x) {
  const double h = 1e-6;
  const Eigen::VectorXd f0 = f(x);
  Eigen::MatrixXd J(f0.size(), x.size());
  for (Eigen::Index j = 0; j < x.size(); ++j) {
    Eigen::VectorXd x_plus = x;
    Eigen::VectorXd x_minus = x;
    x_plus(j) += h;
    x_minus(j) -= h;
    J.col(j) = (f(x_plus) - f(x_minus)) / (2.0 * h);
  }
  return J;
}

const std::vector<Beacon> kBeacons = {{0.0, 0.0}, {100.0, 0.0}, {0.0, 50.0}};

// ---- predicted_ranges ---------------------------------------------------------

TEST(Range2d, PredictedRangesAreDistances) {
  const Eigen::Vector4d state(30.0, 40.0, 5.0, -5.0);
  const Eigen::VectorXd r = predicted_ranges(state, kBeacons);
  ASSERT_EQ(r.size(), 3);
  EXPECT_NEAR(r(0), 50.0, 1e-12);                     // 3-4-5 triangle
  EXPECT_NEAR(r(1), std::hypot(70.0, 40.0), 1e-12);
  EXPECT_NEAR(r(2), std::hypot(30.0, 10.0), 1e-12);
}

TEST(Range2d, PredictedRangesWithNoBeaconsIsEmpty) {
  EXPECT_EQ(predicted_ranges(Eigen::Vector4d::Zero(), {}).size(), 0);
}

TEST(Range2d, VelocityDoesNotChangeRange) {
  const Eigen::VectorXd a = predicted_ranges(Eigen::Vector4d(10.0, 20.0, 0.0, 0.0), kBeacons);
  const Eigen::VectorXd b = predicted_ranges(Eigen::Vector4d(10.0, 20.0, 99.0, -99.0), kBeacons);
  EXPECT_TRUE(a.isApprox(b));
}

// ---- range_jacobian -----------------------------------------------------------

TEST(Range2d, JacobianHasOneRowPerBeacon) {
  const Eigen::MatrixXd H = range_jacobian(Eigen::Vector4d(30.0, 40.0, 0.0, 0.0), kBeacons);
  ASSERT_EQ(H.rows(), 3);
  ASSERT_EQ(H.cols(), 4);
}

TEST(Range2d, JacobianRowIsUnitVectorFromBeaconToReceiver) {
  const Eigen::MatrixXd H = range_jacobian(Eigen::Vector4d(30.0, 40.0, 0.0, 0.0), kBeacons);
  EXPECT_NEAR(H(0, 0), 0.6, 1e-12);  // (30 − 0) / 50
  EXPECT_NEAR(H(0, 1), 0.8, 1e-12);  // (40 − 0) / 50
  EXPECT_DOUBLE_EQ(H(0, 2), 0.0);
  EXPECT_DOUBLE_EQ(H(0, 3), 0.0);
  for (Eigen::Index i = 0; i < H.rows(); ++i) {
    EXPECT_NEAR(H.row(i).head(2).norm(), 1.0, 1e-12) << "row " << i;
  }
}

TEST(Range2d, JacobianMatchesFiniteDifferences) {
  // The most important test: an analytic Jacobian must match the numerical one.
  // A wrong sign or a swapped index here makes an EKF diverge in the field.
  const Eigen::Vector4d state(-12.0, 33.0, 4.0, 1.0);
  const auto h = [](const Eigen::VectorXd& s) { return predicted_ranges(s, kBeacons); };
  const Eigen::MatrixXd numeric = numerical_jacobian(h, state);
  const Eigen::MatrixXd analytic = range_jacobian(state, kBeacons);
  EXPECT_TRUE(analytic.isApprox(numeric, 1e-6)) << "analytic:\n" << analytic << "\nnumeric:\n" << numeric;
}

TEST(Range2d, JacobianRowIsZeroOnTopOfABeacon) {
  const Eigen::MatrixXd H = range_jacobian(Eigen::Vector4d(0.0, 0.0, 0.0, 0.0), kBeacons);
  EXPECT_DOUBLE_EQ(H.row(0).norm(), 0.0);   // no division by zero, no NaN
  EXPECT_TRUE(H.allFinite());
}

// ---- update_with_innovation -------------------------------------------------------

TEST(KalmanFilter, UpdateWithInnovationMatchesLinearUpdate) {
  // For a LINEAR model, z − H x is the innovation, so both updates must agree.
  Eigen::Matrix2d P0;
  P0 << 2.0, 1.0,
        1.0, 1.0;
  Eigen::MatrixXd H(1, 2);
  H << 1.0, 0.0;
  const Eigen::VectorXd z = Eigen::VectorXd::Constant(1, 3.0);
  const Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, 1.0);

  KalmanFilter a(Eigen::Vector2d(0.5, 0.0), P0);
  KalmanFilter b(Eigen::Vector2d(0.5, 0.0), P0);
  a.update(z, H, R);
  b.update_with_innovation(z - H * b.state(), H, R);

  EXPECT_TRUE(a.state().isApprox(b.state()));
  EXPECT_TRUE(a.covariance().isApprox(b.covariance()));
}

TEST(KalmanFilter, UpdateWithZeroInnovationKeepsStateButShrinksCovariance) {
  KalmanFilter kf(Eigen::Vector2d(1.0, 2.0), Eigen::Matrix2d::Identity());
  Eigen::MatrixXd H(1, 2);
  H << 1.0, 0.0;
  kf.update_with_innovation(Eigen::VectorXd::Zero(1), H, Eigen::MatrixXd::Constant(1, 1, 1.0));
  EXPECT_TRUE(kf.state().isApprox(Eigen::Vector2d(1.0, 2.0)));
  EXPECT_NEAR(kf.covariance()(0, 0), 0.5, 1e-12);
}

// ---- the whole EKF ------------------------------------------------------------------

TEST(Ekf, ConvergesToTheTruePositionFromAFarGuess) {
  // A receiver standing still at (20, 30), measuring noisy ranges to 3 beacons
  // once per second. The filter starts 40 m away and must find it.
  const Eigen::Vector4d truth(20.0, 30.0, 0.0, 0.0);
  const double range_std = 0.1;
  const Eigen::MatrixXd R = Eigen::MatrixXd::Identity(3, 3) * (range_std * range_std);

  std::mt19937 rng(3);
  std::normal_distribution<double> noise(0.0, range_std);

  Eigen::Vector4d p0_diagonal(1e4, 1e4, 1.0, 1.0);
  KalmanFilter kf(Eigen::Vector4d(50.0, 0.0, 0.0, 0.0), p0_diagonal.asDiagonal());
  for (int epoch = 0; epoch < 100; ++epoch) {
    kf.predict(constant_velocity_2d_F(1.0), constant_velocity_2d_Q(1.0, 0.01));

    Eigen::VectorXd z = predicted_ranges(truth, kBeacons);
    for (Eigen::Index i = 0; i < z.size(); ++i) z(i) += noise(rng);

    const Eigen::VectorXd y = z - predicted_ranges(kf.state(), kBeacons);
    kf.update_with_innovation(y, range_jacobian(kf.state(), kBeacons), R);
  }
  // The filter's own uncertainty ends near σ = 0.05 m; allow 3σ.
  EXPECT_NEAR(kf.state()(0), 20.0, 0.15);
  EXPECT_NEAR(kf.state()(1), 30.0, 0.15);
}

}  // namespace
}  // namespace fusion
