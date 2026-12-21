/*
░█▀▄░█▀█░█▀▄░█▀█░▀█▀░░░░░█▄█░█▀█░█▀▄░█▀▀░█░░
░█▀▄░█░█░█▀▄░█░█░░█░░░░░░█░█░█░█░█░█░█▀▀░█░░
░▀░▀░▀▀▀░▀▀░░▀▀▀░░▀░░▀▀▀░▀░▀░▀▀▀░▀▀░░▀▀▀░▀▀▀

robot_model.cpp - Thin Pinocchio wrapper for the Panda: forward kinematics, frame Jacobians and a damped least-squares inverse kinematics.
*/

#include "robot_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>


// ─────────────────────────────────────────────────────────────────────────────
// Load the model from a URDF file
// ─────────────────────────────────────────────────────────────────────────────
RobotModel::RobotModel(const std::string& urdf_path) {
    std::cout << "==urdf_path = " << urdf_path << std::endl;
  pinocchio::urdf::buildModel(urdf_path, model_);
  data_ = pinocchio::Data(model_);
}

// ─────────────────────────────────────────────────────────────────────────────
// Resolve a frame name to its Pinocchio index, throwing if absent
// ─────────────────────────────────────────────────────────────────────────────
pinocchio::FrameIndex RobotModel::GetFrameIndexOrThrow(
    const std::string& frame_name) const {
  if (!model_.existFrame(frame_name)) {
    throw std::runtime_error("Frame not found in URDF: " + frame_name);
  }
  return model_.getFrameId(frame_name);
}

// ─────────────────────────────────────────────────────────────────────────────
// Update internal kinematic data for configuration q
// ─────────────────────────────────────────────────────────────────────────────
void RobotModel::ComputeFK(const Eigen::VectorXd& q) const {
  if (q.size() != model_.nq) {
    throw std::runtime_error("Joint vector size does not match model DOF");
  }
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
}

// ─────────────────────────────────────────────────────────────────────────────
// Pose of a named frame at configuration q
// ─────────────────────────────────────────────────────────────────────────────
Eigen::Isometry3d RobotModel::GetJointPose(const std::string& frame_name,
                                            const Eigen::VectorXd& q) const {
  ComputeFK(q);
  return GetJointPose(frame_name);
}

// ─────────────────────────────────────────────────────────────────────────────
// Pose of a named frame using the last configuration passed to ComputeFK
// ─────────────────────────────────────────────────────────────────────────────
Eigen::Isometry3d RobotModel::GetJointPose(
    const std::string& frame_name) const {
  const pinocchio::FrameIndex frame_id = GetFrameIndexOrThrow(frame_name);
  const pinocchio::SE3& placement = data_.oMf[frame_id];

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = placement.rotation();
  pose.translation() = placement.translation();
  return pose;
}

// ─────────────────────────────────────────────────────────────────────────────
// Geometric Jacobian of a named frame at configuration q
// ─────────────────────────────────────────────────────────────────────────────
Eigen::MatrixXd RobotModel::ComputeJacobian(const std::string& frame_name,
                                             const Eigen::VectorXd& q) const {
  if (q.size() != model_.nq) {
    throw std::runtime_error("Joint vector size does not match model DOF");
  }
  const pinocchio::FrameIndex frame_id = GetFrameIndexOrThrow(frame_name);

  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);

  Eigen::MatrixXd J(6, model_.nv);
  J.setZero();
  pinocchio::computeFrameJacobian(
      model_, data_, q, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, J);
  return J;
}

// ─────────────────────────────────────────────────────────────────────────────
// Finite-difference derivative of the frame Jacobian at configuration q
// ─────────────────────────────────────────────────────────────────────────────
Eigen::MatrixXd RobotModel::ComputeDerivativeJacobian(const std::string& frame_name,
                                             const Eigen::VectorXd& q) const {
    constexpr double eps = 0.000001;

    Eigen::MatrixXd J = ComputeJacobian(frame_name, q);

    Eigen::VectorXd q_e = (q.array() + eps).matrix();
    Eigen::MatrixXd J_e = ComputeJacobian(frame_name, q_e);

    return (J_e - J)/eps;
}

// ─────────────────────────────────────────────────────────────────────────────
// Damped-least-squares inverse kinematics to reach a target pose
//
// The solver uses an adaptive Levenberg-Marquardt damping, caps every step,
// clamps the configuration to the joint limits and projects a small pull
// toward q_init through the damped nullspace. The last term keeps redundant
// joints on the same branch as the seed, so consecutive waypoints of a
// Cartesian trajectory reconstruct a continuous joint-space path instead of
// jumping across wrist/elbow configurations (or winding joints past limits)
// near singularities.
// ─────────────────────────────────────────────────────────────────────────────
bool RobotModel::ComputeIK(const std::string& frame_name,
                            const Eigen::Isometry3d& target_pose,
                            const Eigen::VectorXd& q_init,
                            Eigen::VectorXd* q_result,
                            double eps,
                            int max_iters,
                            double damping) const {
  if (q_init.size() != model_.nq) {
    throw std::runtime_error("IK seed size does not match model DOF");
  }
  const pinocchio::FrameIndex frame_id = GetFrameIndexOrThrow(frame_name);

  pinocchio::SE3 target;
  target.rotation() = target_pose.linear();
  target.translation() = target_pose.translation();

  // ── Local working copies ────────────────────────────────────────────────
  pinocchio::Data data(model_);

  const Eigen::VectorXd q_min = model_.lowerPositionLimit;
  const Eigen::VectorXd q_max = model_.upperPositionLimit;
  const auto clamp_limits = [&](const Eigen::VectorXd& qv) {
    Eigen::VectorXd out = qv;
    if (q_min.size() == out.size() && q_max.size() == out.size()) {
      out = out.cwiseMax(q_min).cwiseMin(q_max);
    }
    return out;
  };

  const Eigen::VectorXd q_seed = clamp_limits(q_init);
  Eigen::VectorXd q = q_seed;
  double lambda = std::max(1e-3, damping);
  const double lambda_min = std::max(1e-9, damping);
  const double lambda_max = 1e6;
  constexpr double max_step = 0.3;   // rad, infinity-norm cap per iteration
  constexpr double null_gain = 0.05; // pull toward the seed inside nullspace

  Eigen::MatrixXd J(6, model_.nv);
  bool converged = false;

  for (int i = 0; i < max_iters; ++i) {
    pinocchio::forwardKinematics(model_, data, q);
    pinocchio::updateFramePlacements(model_, data);

    // ── Pose error twist ──────────────────────────────────────────────────
    const pinocchio::Motion err_motion =
        pinocchio::log6(data.oMf[frame_id].actInv(target));
    const Eigen::Matrix<double, 6, 1> err = err_motion.toVector();
    const double err_norm = err.norm();
    if (!std::isfinite(err_norm)) break;

    if (err_norm < eps) {
      if (q_result != nullptr) *q_result = q;
      return true;
    }

    J.setZero();
    pinocchio::computeFrameJacobian(model_, data, q, frame_id,
                                     pinocchio::LOCAL, J);

    // ── Adaptive damped-least-squares update ──────────────────────────────
    const Eigen::Matrix<double, 6, 6> A =
        J * J.transpose() + lambda * Eigen::Matrix<double, 6, 6>::Identity();
    const Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(A);
    const Eigen::Matrix<double, 6, 1> y = ldlt.solve(err);
    if (!y.allFinite()) {
      lambda = std::min(lambda * 10.0, lambda_max);
      if (lambda >= lambda_max) break;
      continue;
    }

    Eigen::VectorXd dq = J.transpose() * y;

    // Secondary objective: stay near the seed (the previous waypoint) in the
    // damped nullspace of the task Jacobian. This does not bias the pose.
    const Eigen::VectorXd dq_pref = q_seed - q;
    const Eigen::VectorXd dq_null =
        dq_pref - J.transpose() * ldlt.solve(J * dq_pref);
    dq += null_gain * dq_null;

    const double step_inf = dq.cwiseAbs().maxCoeff();
    if (!std::isfinite(step_inf)) break;
    if (step_inf > max_step) dq *= (max_step / step_inf);

    Eigen::VectorXd q_next(model_.nq);
    pinocchio::integrate(model_, q, dq, q_next);
    q_next = clamp_limits(q_next);

    // ── Levenberg-Marquardt accept/reject step ────────────────────────────
    pinocchio::forwardKinematics(model_, data, q_next);
    pinocchio::updateFramePlacements(model_, data);
    const Eigen::Matrix<double, 6, 1> err_next =
        pinocchio::log6(data.oMf[frame_id].actInv(target)).toVector();
    const double err_next_norm = err_next.norm();

    if (std::isfinite(err_next_norm) && err_next_norm < err_norm) {
      q = q_next;
      lambda = std::max(lambda * 0.5, lambda_min);
      if (err_next_norm < eps) {
        converged = true;
        break;
      }
    } else {
      lambda = std::min(lambda * 10.0, lambda_max);
      if (lambda >= lambda_max) break;
    }
  }

  if (converged && q_result != nullptr) {
    *q_result = q;
  }
  return converged;
}
