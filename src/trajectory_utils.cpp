/*
░▀█▀░█▀▄░█▀█░▀▀█░█▀▀░█▀▀░▀█▀░█▀█░█▀▄░█░█░░░░░█░█░▀█▀░▀█▀░█░░░█▀▀
░░█░░█▀▄░█▀█░░░█░█▀▀░█░░░░█░░█░█░█▀▄░░█░░░░░░█░█░░█░░░█░░█░░░▀▀█
░░▀░░▀░▀░▀░▀░▀▀░░▀▀▀░▀▀▀░░▀░░▀▀▀░▀░▀░░▀░░▀▀▀░▀▀▀░░▀░░▀▀▀░▀▀▀░▀▀▀

trajectory_utils.cpp - Quintic trajectory generation and point-to-point trajectory assembly with IK on the recorded waypoints.
*/

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "trajectory_utils.hpp"
#include "robot_model.hpp"
#include "trajectory_loader.hpp"
#include "core.hpp"

namespace fs = std::filesystem;
std::vector<Eigen::VectorXd> q_robot;
std::vector<double> t_robot;
std::vector<double> t_data;  // mirror of t_robot, kept for the debug dumps below

// Peak velocity/acceleration of the trajectory as it was loaded, before any
// slow-down or resume rebuild modifies q_robot/t_robot. computeAddedTime uses
// these values so every resume targets the same reference speed.
double reference_v_peak = 0.0;
double reference_a_peak = 0.0;

// ─────────────────────────────────────────────────────────────────────────────
// Update reference dynamics
// ─────────────────────────────────────────────────────────────────────────────
void update_reference_dynamics(const Trajectory& traj) {
    reference_v_peak = 0.0;
    reference_a_peak = 0.0;
    for (const Waypoint& wp : traj.wp) {
        reference_v_peak = std::max(reference_v_peak,
                                    wp.qd.cwiseAbs().maxCoeff());
        reference_a_peak = std::max(reference_a_peak,
                                    wp.qdd.cwiseAbs().maxCoeff());
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Sample a quintic polynomial trajectory between x0 and x1
// ─────────────────────────────────────────────────────────────────────────────
Traj QuinticPolyTraj(const Eigen::VectorXd& x0, const Eigen::VectorXd& x1,
                     double T, double dt, int n,
                     const Eigen::VectorXd& v0,
                     const Eigen::VectorXd& a0,
                     const Eigen::VectorXd& v1,
                     const Eigen::VectorXd& a1) {
    const int d = static_cast<int>(x0.size());
    assert(x1.size() == d && v0.size() == d && a0.size() == d &&
           v1.size() == d && a1.size() == d);

    Traj tr{Eigen::MatrixXd(d, n), Eigen::MatrixXd(d, n), Eigen::MatrixXd(d, n)};

    const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;

    const Eigen::VectorXd c0 = x0;
    const Eigen::VectorXd c1 = v0;
    const Eigen::VectorXd c2 = 0.5 * a0;

    const Eigen::VectorXd c3 = ( 20.0 * (x1 - x0) - (8.0 * v1 + 12.0 * v0) * T
                                 - (3.0 * a0 - a1) * T2) / (2.0 * T3);
    const Eigen::VectorXd c4 = (-30.0 * (x1 - x0) + (14.0 * v1 + 16.0 * v0) * T
                                 + (3.0 * a0 - 2.0 * a1) * T2) / (2.0 * T4);
    const Eigen::VectorXd c5 = ( 12.0 * (x1 - x0) - 6.0 * (v1 + v0) * T
                                 - (a0 - a1) * T2) / (2.0 * T5);

    for (int k = 0; k < n; ++k) {
        const double t  = std::min(k * dt, T);
        const double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;

        tr.p.col(k) = c0 + c1 * t + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5;
        tr.v.col(k) = c1 + 2.0 * c2 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4;
        tr.a.col(k) = 2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3;
    }
    return tr;
}


// ─────────────────────────────────────────────────────────────────────────────
// Append one quintic segment to the output trajectory
// ─────────────────────────────────────────────────────────────────────────────
void build_p2p_traj(const Eigen::VectorXd& a, const Eigen::VectorXd& b,
                    std::vector<double>* vnorm, Trajectory& out, const double t_end,
                    double& t, RobotModel& robot, double dt,
                    const Eigen::VectorXd& va,
                    const Eigen::VectorXd& aa,
                    const Eigen::VectorXd& vb,
                    const Eigen::VectorXd& ab) {
    // The segment is sampled at the control rate, so that the playback
    // takes exactly the recorded duration.

    const int n = std::max(2, static_cast<int>(std::lround(t_end / dt)));

    Traj tr = QuinticPolyTraj(a, b, t_end, dt, n, va, aa, vb, ab);

    for (int k = 0; k < n; ++k) {
        const Eigen::VectorXd q   = tr.p.col(k);
        const Eigen::VectorXd qd  = tr.v.col(k);
        const Eigen::VectorXd qdd = tr.a.col(k);

        const Eigen::Matrix<double, 6, 1> v = robot.ComputeJacobian("panda_link8", q) * qd;

        Waypoint wp;
        wp.q = q;
        wp.qd = qd;
        wp.qdd = qdd;
        wp.p = robot.GetJointPose("panda_link8", q).translation();
        wp.pd = v.head<3>();
        wp.timestamp = dt * t++;
        out.wp.push_back(wp);
        if (vnorm) vnorm->push_back(v.norm());
    }
}


// ─────────────────────────────────────────────────────────────────────────────
// Compute added time for restarting the trajectory
// ─────────────────────────────────────────────────────────────────────────────
double computeAddedTime(const Eigen::VectorXd& q_end, const Eigen::VectorXd& q_c)
{
    static const KinematicsLimits limits;

    // Peaks of the original reference trajectory, captured right after it is
    // built from q_robot/t_robot and before any slow-down/resume rebuild
    // mutates those vectors. The resume segment is timed as a trapezoid whose
    // cruise velocity is the reference peak velocity.
    const Eigen::VectorXd q_p_lim  = limits.qd_limits.row(1).transpose();
    const Eigen::VectorXd q_pp_lim = limits.qdd_limits.row(1).transpose();

    double v_peak = std::min(reference_v_peak, q_p_lim.minCoeff());
    if (!(v_peak > 1e-9)) v_peak = q_p_lim.minCoeff();
    // Acceleration is taken from the same original reference trajectory, so
    // the trapezoid uses the reference's own motion envelope and reaches its
    // peak velocity whenever the remaining displacement is long enough.
    double a_path = std::min(reference_a_peak, q_pp_lim.minCoeff());
    if (!(a_path > 1e-9)) a_path = q_pp_lim.minCoeff();

    // Scalar path displacement of the most constrained joint, as in
    // limit_velocity(): one trapezoidal profile shared by all joints.
    const Eigen::VectorXd dq = q_end - q_c;
    const double d_path = dq.cwiseAbs().maxCoeff();
    if (!(d_path > 1e-12)) return 0.5;

    const double d_acc = v_peak * v_peak / (2.0 * a_path);

    double t_trap;
    if (2.0 * d_acc < d_path) {
        // Trapezoid: accelerate to the reference peak, cruise, decelerate.
        t_trap = d_path / v_peak + v_peak / a_path;
    } else {
        // The segment is too short to reach the reference peak: triangular.
        t_trap = 2.0 * std::sqrt(d_path / a_path);
    }

    // Preserve the existing minimum duration for short resume segments.
    return std::max({t_trap, 0.5});
}


namespace {

// Estimated velocity/acceleration at every sparse waypoint. Passing these to
// QuinticPolyTraj makes q, qd and qdd continuous across segment boundaries
// instead of forcing every waypoint to be a full stop with zero acceleration.
struct WaypointDerivatives {
    std::vector<Eigen::VectorXd> qd;
    std::vector<Eigen::VectorXd> qdd;
};

// ─────────────────────────────────────────────────────────────────────────────
// Estimate waypoint derivatives
// ─────────────────────────────────────────────────────────────────────────────
WaypointDerivatives estimate_waypoint_derivatives(
        const std::vector<Eigen::VectorXd>& q,
        const std::vector<double>& t,
        double velocity_factor = 0.3,
        double acceleration_factor = 0.1) {
    const size_t m = std::min(q.size(), t.size());
    WaypointDerivatives d;
    if (m == 0) return d;

    const int ndof = static_cast<int>(q[0].size());
    d.qd.assign(m, Eigen::VectorXd::Zero(ndof));
    d.qdd.assign(m, Eigen::VectorXd::Zero(ndof));
    if (m < 3) return d;

    static const KinematicsLimits limits;
    const Eigen::VectorXd vmax = limits.qd_limits.row(1).transpose() * velocity_factor;
    const Eigen::VectorXd amax = limits.qdd_limits.row(1).transpose() * acceleration_factor;

    for (size_t i = 1; i + 1 < m; ++i) {
        const double h = t[i] - t[i - 1];
        const double k = t[i + 1] - t[i];
        if (!(h > 0.0) || !(k > 0.0)) continue;

        // Quadratic interpolation through (i-1, i, i+1). For uniform sampling
        // these reduce to the usual central differences.
        d.qd[i] = (k * k * (q[i] - q[i - 1]) + h * h * (q[i + 1] - q[i])) /
                  (h * k * (h + k));
        d.qdd[i] = 2.0 * ((q[i + 1] - q[i]) / k - (q[i] - q[i - 1]) / h) /
                   (h + k);

        d.qd[i] = d.qd[i].cwiseMax(-vmax).cwiseMin(vmax);
        d.qdd[i] = d.qdd[i].cwiseMax(-amax).cwiseMin(amax);
    }
    return d;
}

// Keep externally supplied derivatives (resume/stop states) inside the same
// safety envelope as the estimated ones.
// ─────────────────────────────────────────────────────────────────────────────
// Clamp derivatives
// ─────────────────────────────────────────────────────────────────────────────
void clamp_derivatives(Eigen::VectorXd& qd, Eigen::VectorXd& qdd) {
    static const KinematicsLimits limits;
    const Eigen::VectorXd vmax = limits.qd_limits.row(1).transpose() * 0.3;
    const Eigen::VectorXd amax = limits.qdd_limits.row(1).transpose() * 0.1;
    if (qd.size() == vmax.size()) qd = qd.cwiseMax(-vmax).cwiseMin(vmax);
    if (qdd.size() == amax.size()) qdd = qdd.cwiseMax(-amax).cwiseMin(amax);
}

}  // namespace

// ─────────────────────────────────────────────────────────────────────────────
// Build a point-to-point trajectory from the waypoints of a trajectory set
// ─────────────────────────────────────────────────────────────────────────────
Trajectory load_trajectory(RobotModel& robot, const std::string& c_dir, int n_traj,
                               double dt) {

    // ── Waypoint and time loading ───────────────────────────────────────────
    const fs::path traj_dir =
        fs::path(c_dir) / "src" / "trajectories" / ("test" + std::to_string(n_traj));

    // The waypoint format (Cartesian or joint space) is detected from the
    // files that are present in the trajectory directory.
    TrajectoryData data = loadTrajectorySet(traj_dir);

    // These vectors are module-level state reused by restart/resume. Clear them
    // before every load, otherwise a reload appends a second copy of the whole
    // trajectory and corrupt the resume indices.
    q_robot.clear();
    t_robot.clear();
    t_data.clear();

    if (data.p.empty() && data.q.empty()) {
        throw std::runtime_error(traj_dir.string() + ": the trajectory holds no waypoints");
    }
    if (data.t.size() < 2) {
        throw std::runtime_error(traj_dir.string() + ": the trajectory needs at least 2 waypoints");
    }

    // ── Joint waypoints ─────────────────────────────────────────────────────
    // Cartesian waypoints are solved with the inverse kinematics, joint
    // waypoints are already configurations and are used as they are.
    Eigen::VectorXd q_base(7);
    q_base << 0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785;

    // Fixed orientation of the end effector for the Cartesian waypoints (only
    // the position is taken from the file).
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    R(1, 1) = -1.0;
    R(2, 2) = -1.0;

    if (data.isJointSpace()) {
        for (auto q : data.q) {
            q_robot.push_back(q);
        }
        std::cout << "Loaded " << q_robot.size() << " joint-space waypoints from "
                  << traj_dir << std::endl;
    }
    else {
        q_robot.reserve(data.p.size());
        for (size_t i = 0; i < data.p.size(); ++i) {
            Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
            T.linear() = R;
            T.translation() = data.p[i];

            // Continue from the previous solution so that the redundant
            // joints stay on the same branch and the joint-space
            // reconstruction is continuous; only the first waypoint starts
            // from the reference configuration. If continuation fails, retry
            // from the reference configuration.
            Eigen::VectorXd q;
            bool ok = false;
            ok = robot.ComputeIK("panda_link8", T, q_base, &q);
            
            if (!ok) {
                ok = robot.ComputeIK("panda_link8", T, q_base, &q);
                if (i > 0) {
                    ok = robot.ComputeIK("panda_link8", T, q_robot.back(), &q);
                }
            }
            if (!ok) {
                throw std::runtime_error("IK failed for waypoint " + std::to_string(i) +
                                         " of " + traj_dir.string());
            }
            q_robot.push_back(q);
        }
        std::cout << "Loaded " << q_robot.size() << " Cartesian waypoints from "
                  << traj_dir << " and solved the IK for each of them" << std::endl;
    }

    for (auto t : data.t) {
        t_robot.push_back(t);
    }

    t_data = t_robot;

    // ── Segment assembly ────────────────────────────────────────────────────
    const size_t n_seg = q_robot.size() - 1;
    const WaypointDerivatives deriv = estimate_waypoint_derivatives(q_robot, t_robot);
    std::vector<double> v_norm;
    int N = t_robot[t_robot.size() - 1]/dt;
    Trajectory traj;
    // traj.status.push_back("running");
    traj.wp.reserve(N);

    double t = 0;
    for (size_t i = 0; i < n_seg; ++i) {
        const double t_end = t_robot[i + 1] - t_robot[i];
        if (t_end <= 0.0) {
            // A segment with no duration carries no motion: skip it instead of
            // building a degenerate polynomial (which would divide by zero).
            std::cout << "Skipping segment " << i << ": its duration is not positive"
                      << std::endl;
            continue;
        }
        build_p2p_traj(q_robot[i], q_robot[i + 1], &v_norm, traj, t_end, t, robot, dt,
                       deriv.qd[i], deriv.qdd[i], deriv.qd[i + 1], deriv.qdd[i + 1]);
    }

    if (traj.wp.empty()) {
        throw std::runtime_error(traj_dir.string() + ": the trajectory holds no motion");
    }

    // ── Velocity statistics ─────────────────────────────────────────────────
    double v_max = *std::max_element(v_norm.begin(), v_norm.end());
    double v_rms = 0;
    for (double x : v_norm) v_rms += x * x;
    v_rms = std::sqrt(v_rms / v_norm.size());

    // Capture the peaks of the original reference before any rebuild mutates
    // q_robot/t_robot. computeAddedTime() uses them for its trapezoid.
    update_reference_dynamics(traj);

    return traj;
}


// ─────────────────────────────────────────────────────────────────────────────
// Rebuild helpers
// ─────────────────────────────────────────────────────────────────────────────
namespace {

// Number of samples build_p2p_traj produces for the segments [0, n_seg)
size_t sampled_prefix(const std::vector<double>& t_wp, size_t n_seg, double dt) {
    size_t n = 0;
    for (size_t i = 0; i < n_seg && i + 1 < t_wp.size(); ++i) {
        const double t_end = t_wp[i + 1] - t_wp[i];
        if (t_end <= 0.0) continue;
        n += static_cast<size_t>(std::max(2, static_cast<int>(std::lround(t_end / dt))));
    }
    return n;
}

// Drop every sample that belongs to a segment which is going to be rebuilt and
// return the number of samples that are kept.
size_t truncate_trajectory(Trajectory& traj, size_t n_keep) {
    n_keep = std::min(n_keep, traj.wp.size());
    traj.wp.resize(n_keep);
    return n_keep;
}

}  // namespace





// ─────────────────────────────────────────────────────────────────────────────
// Build a point-to-point emergency stop trajectory
// ─────────────────────────────────────────────────────────────────────────────
size_t stop_trajectory(Trajectory& traj, RobotModel& robot,
                       const Eigen::VectorXd& q_stop,
                       const Eigen::VectorXd& qd_stop, const Eigen::VectorXd& qdd_stop,
                       const double& t_stop, const double& stop_duration, double dt) {
    // The stop status usually references an element of traj (traj.wp[r_idx].q),
    // which is modified below: work on copies.
    const Eigen::VectorXd q_stop_c  = q_stop;
    const Eigen::VectorXd qd_stop_c = qd_stop;
    const Eigen::VectorXd qdd_stop_c = qdd_stop;

    // ── Adding stop waypoint ────────────────────────────────────────────────
    size_t ins = 0;
    while (ins < t_robot.size() && t_robot[ins] < t_stop) ins++;

    std::vector<Eigen::VectorXd> q_robot_temp;
    std::vector<double> t_robot_temp;
    q_robot_temp.reserve(q_robot.size() + 2);
    t_robot_temp.reserve(q_robot.size() + 2);

    // std::cout << std::endl;
    // std::cout << "t_data: ";
    // for (const auto& t : t_data) {
    //     std::cout << t << " ";
    // }
    // std::cout << std::endl;
    // std::cout << std::endl;

    // Offset added to the recorded timestamps of the waypoints that are
    // still to be reached. It is computed from the time actually left in
    // the interrupted segment once the restart point is inserted.
    for (size_t i = 0; i <= q_robot.size(); ++i) {
        if (i == ins) {
            q_robot_temp.push_back(q_stop_c);
            q_robot_temp.push_back(q_stop_c);
            t_robot_temp.push_back(t_stop);
            t_robot_temp.push_back(t_stop + stop_duration);
        }

        if (i == q_robot.size()) break;
        i < ins ? t_robot_temp.push_back(t_robot[i]) : t_robot_temp.push_back(t_robot[i] + stop_duration);
        q_robot_temp.push_back(q_robot[i]);
    }

    q_robot = q_robot_temp;
    t_robot = t_robot_temp;
    t_data = t_robot;

    // std::cout << std::endl;
    // std::cout << "t_robot: ";
    // for (const auto& t : t_robot) {
    //     std::cout << t << " ";
    // }
    // std::cout << std::endl;
    // std::cout << std::endl;


    // Re-estimate derivatives on the new sparse timeline. The first inserted
    // waypoint keeps the robot's actual state, so the approach segment does not
    // jump to zero velocity; the second one is the steady state reached at the
    // end of the braking segment.
    WaypointDerivatives deriv = estimate_waypoint_derivatives(q_robot, t_robot);
    if (ins < deriv.qd.size()) {
        deriv.qd[ins] = qd_stop_c;
        deriv.qdd[ins] = qdd_stop_c;
        clamp_derivatives(deriv.qd[ins], deriv.qdd[ins]);
    }
    if (ins + 1 < deriv.qd.size()) {
        deriv.qd[ins + 1].setZero();
        deriv.qdd[ins + 1].setZero();
    }

    // ── Partial segment assembly ────────────────────────────────────────────
    // The waypoints before the stop point are unchanged, so the samples of the
    // trajectory leading up to them are kept. Only the segment that ends at
    // the inserted stop waypoint (ins - 1) and the following ones are rebuilt,
    // starting from the insertion index.
    const size_t first_seg = ins > 0 ? ins - 1 : 0;
    const size_t keep = truncate_trajectory(traj, sampled_prefix(t_robot, first_seg, dt));
    double t = t_robot[first_seg] / dt;

    for (size_t i = first_seg; i + 1 < q_robot.size(); ++i) {
        const double t_end = t_robot[i + 1] - t_robot[i];
        if (t_end <= 0.0) {
            // A segment with no duration carries no motion: skip it instead of
            // building a degenerate polynomial (which would divide by zero).
            std::cout << "Skipping segment " << i << ": its duration is not positive"
                      << std::endl;
            continue;
        }
        build_p2p_traj(q_robot[i], q_robot[i + 1], nullptr, traj, t_end, t, robot, dt,
                       deriv.qd[i], deriv.qdd[i], deriv.qd[i + 1], deriv.qdd[i + 1]);
    }

    // Index of the last sample of the inserted stop: the stop segment is at
    // index `ins` (q_stop -> q_stop) and spans the hold duration.
    const size_t stop_end = sampled_prefix(t_robot, ins + 1, dt);
    return stop_end > 0 ? stop_end - 1 : 0;
}


// ─────────────────────────────────────────────────────────────────────────────
// Build a point-to-point slow-down trajectory.
// ─────────────────────────────────────────────────────────────────────────────
// Instead of completely stopping the robot, this function only slows it down:
// the robot is decelerated from its current velocity to a constant peak
// velocity equal to `velocity_PFL` and then keeps following its previous
// trajectory. Returns the index of the last sample of the inserted
// slow-down segment.
// ─────────────────────────────────────────────────────────────────────────────
size_t slow_down_trajctory(Trajectory& traj, RobotModel& robot,
                           const Eigen::VectorXd& q_stop,
                           const Eigen::VectorXd& qd_stop, const Eigen::VectorXd& qdd_stop,
                           const double& t_stop, const double& stop_duration, double dt,
                           double velocity_PFL) {
    // The stop status usually references an element of traj (traj.wp[r_idx].q),
    // which is modified below: work on copies.
    const Eigen::VectorXd q_stop_c  = q_stop;
    const Eigen::VectorXd qd_stop_c = qd_stop;
    const Eigen::VectorXd qdd_stop_c = qdd_stop;

    // ── Adding slow-down waypoint ────────────────────────────────────────────────
    size_t ins = 0;
    while (ins < t_robot.size() && t_robot[ins] < t_stop) ins++;

    // Path-consistent limit point: position reached after decelerating from
    // the current velocity to velocity_PFL over stop_duration, along the
    // nominal trajectory direction toward the next waypoint.
    const double vd_norm = qd_stop_c.norm();
    const double v_target = std::min(velocity_PFL, vd_norm);
    const double s_decel = stop_duration * (vd_norm + v_target) / 2.0;
    Eigen::VectorXd q_limit_c = q_stop_c;
    if (ins < q_robot.size()) {
        const Eigen::VectorXd dq_path = q_robot[ins] - q_stop_c;
        const double dq_norm = dq_path.norm();
        if (dq_norm > 1e-12 && s_decel > 1e-12) {
            q_limit_c = q_stop_c + (dq_path / dq_norm) * std::min(s_decel, dq_norm);
        }
    }

    std::vector<Eigen::VectorXd> q_robot_temp;
    std::vector<double> t_robot_temp;
    q_robot_temp.reserve(q_robot.size() + 2);
    t_robot_temp.reserve(q_robot.size() + 2);

    // std::cout << std::endl;
    // std::cout << "t_data: ";
    // for (const auto& t : t_data) {
    //     std::cout << t << " ";
    // }
    // std::cout << std::endl;
    // std::cout << std::endl;


    // std::cout << "t_data (size " << t_data.size() << "):\n";
    // for (size_t i = 0; i < t_data.size(); ++i) {
    //     std::cout << "  [" << i << "] " << t_data[i] << "\n";
    // }

    // Offset added to the recorded timestamps of the waypoints that are
    // still to be reached. It is computed from the time actually left in
    // the interrupted segment once the restart point is inserted.
    for (size_t i = 0; i <= q_robot.size(); ++i) {
        if (i == ins) {
            q_robot_temp.push_back(q_stop_c);
            q_robot_temp.push_back(q_limit_c);
            t_robot_temp.push_back(t_stop);
            t_robot_temp.push_back(t_stop + stop_duration);
        }

        if (i == q_robot.size()) break;
        i < ins ? t_robot_temp.push_back(t_robot[i]) : t_robot_temp.push_back(t_robot[i] + stop_duration);
        q_robot_temp.push_back(q_robot[i]);
    }

    

    // std::cout << std::endl;
    // std::cout << "t_robot: ";
    // for (const auto& t : t_robot) {
    //     std::cout << t << " ";
    // }
    // std::cout << std::endl;
    // std::cout << std::endl;


    // ── Re-time every remaining segment to run at constant peak velocity PFL ─
    // From the slow-down point on, stretch/compress each segment so its peak
    // joint velocity equals velocity_PFL, until the end of the trajectory.
    // A zero-end-velocity quintic over time T has peak velocity 15*d/(8*T) per
    // joint (d = joint displacement), hence T = 15*max|dq|/(8*velocity_PFL).
    double t_accum = t_stop + stop_duration;  // time at q_robot[ins + 1]
    for (size_t i = ins + 1; i + 1 < q_robot_temp.size(); ++i) {
        const Eigen::VectorXd dq = q_robot_temp[i + 1] - q_robot_temp[i];
        const double dq_max = dq.cwiseAbs().maxCoeff();
        const double T = (dq_max > 1e-12 && velocity_PFL > 1e-9)
                             ? (15.0 * dq_max) / (8.0 * velocity_PFL)
                             : dt;
        t_accum += std::max(T, dt);
        t_robot_temp[i + 1] = t_accum;
    }

    q_robot = q_robot_temp;
    t_robot = t_robot_temp;


    // Velocity the robot keeps after the slow-down: same direction as the
    // current motion, with magnitude equal to velocity_PFL.
    Eigen::VectorXd v_slow = Eigen::VectorXd::Zero(qd_stop_c.size());
    if (vd_norm > 1e-9) {
        v_slow = qd_stop_c * (velocity_PFL / vd_norm);
    }
    Eigen::VectorXd a_slow = Eigen::VectorXd::Zero(qd_stop_c.size());
    clamp_derivatives(v_slow, a_slow);

    // Re-estimate derivatives on the re-timed timeline. The insertion keeps the
    // actual robot state, and the point after the braking segment starts the
    // slow-speed cruise with zero acceleration.
    WaypointDerivatives deriv = estimate_waypoint_derivatives(q_robot_temp, t_robot_temp);
    if (ins < deriv.qd.size()) {
        deriv.qd[ins] = qd_stop_c;
        deriv.qdd[ins] = qdd_stop_c;
        clamp_derivatives(deriv.qd[ins], deriv.qdd[ins]);
    }
    if (ins + 1 < deriv.qd.size()) {
        deriv.qd[ins + 1] = v_slow;
        deriv.qdd[ins + 1].setZero();
    }

    // ── Partial segment assembly ────────────────────────────────────────────────
    // The waypoints before the slow-down point are unchanged, so the samples of
    // the trajectory leading up to them are kept. Only the segment that ends at
    // the inserted slow-down waypoint (ins - 1) and the following ones are
    // rebuilt, starting from the insertion index. Every segment from the
    // slow-down point onward is executed at peak velocity velocity_PFL.
    const size_t first_seg = ins > 0 ? ins - 1 : 0;
    const size_t keep = truncate_trajectory(traj, sampled_prefix(t_robot_temp, first_seg, dt));
    double t = t_robot_temp[first_seg] / dt;

    for (size_t i = first_seg; i + 1 < q_robot_temp.size(); ++i) {
        const double t_end = t_robot_temp[i + 1] - t_robot_temp[i];
        if (t_end <= 0.0) {
            // A segment with no duration carries no motion: skip it instead of
            // building a degenerate polynomial (which would divide by zero).
            std::cout << "Skipping segment " << i << ": its duration is not positive"
                      << std::endl;
            continue;
        }
        build_p2p_traj(q_robot_temp[i], q_robot_temp[i + 1], nullptr, traj, t_end, t, robot, dt,
                       deriv.qd[i], deriv.qdd[i], deriv.qd[i + 1], deriv.qdd[i + 1]);
    }

    // Index of the last sample of the inserted slow-down segment: the segment
    // at index `ins` (q_stop -> q_limit_c) spans the slow-down duration.
    const size_t slow_end = sampled_prefix(t_robot_temp, ins + 1, dt);
    return slow_end > 0 ? slow_end - 1 : 0;
}


// ─────────────────────────────────────────────────────────────────────────────
// Rebuild a point-to-point trajectory resuming from current motion status
// ─────────────────────────────────────────────────────────────────────────────
// Same structure as restart_trajectory, but the first rebuilt segment starts
// from the current velocity and acceleration (qd_resume, qdd_resume) instead of
// a steady status (zero velocity/acceleration), so the robot keeps its motion
// momentum when resuming the remaining trajectory.
// ─────────────────────────────────────────────────────────────────────────────
void restart_trajectory(Trajectory& traj, RobotModel& robot,
                       const Eigen::VectorXd& q_resume,
                       const Eigen::VectorXd& qd_resume, const Eigen::VectorXd& qdd_resume,
                       const double& t_resume, double dt) {
    // The resume status usually references an element of traj
    // (traj.wp[r_idx].q), which is modified below: work on copies.
    const Eigen::VectorXd q_resume_c  = q_resume;
    const Eigen::VectorXd qd_resume_c = qd_resume;
    const Eigen::VectorXd qdd_resume_c = qdd_resume;

    // std::cout << "q_resume_c = " << q_resume_c.transpose() << std::endl;

    // ── Resume time ────────────────────────────────────────────────────────
    // Only the waypoints whose timestamp is strictly smaller than the resume
    // time are kept: the trajectory is rebuilt from that point onward.
    if (!(t_resume > 0.0)) return;

    size_t ins = 0;
    while (ins < t_robot.size() && t_robot[ins] < t_resume) ins++;

    std::vector<Eigen::VectorXd> q_robot_temp;
    std::vector<double> t_robot_temp;
    q_robot_temp.reserve(q_robot.size() + 1);
    t_robot_temp.reserve(q_robot.size() + 1);


    // std::cout << "q_robot (size " << q_robot.size() << "):\n";
    // for (size_t i = 0; i < q_robot.size(); ++i) {
    //     std::cout << "  [" << i << "] " << q_robot[i].transpose() << "\n";
    // }
// 
    // std::cout << "t_robot (size " << t_robot.size() << "):\n";
    // for (size_t i = 0; i < t_robot.size(); ++i) {
    //     std::cout << "  [" << i << "] " << t_robot[i] << "\n";
    // }




    // // Offset added to the recorded timestamps of the waypoints that are
    // // still to be reached. It is computed from the time actually left in
    // // the interrupted segment once the resume point is inserted.
    // double t_gap = 0.0;
    // for (size_t i = 0; i <= q_robot.size(); ++i) {
    //     if (i == q_robot.size()) {
    //         // The resume point is the new last waypoint.
    //         if (i == ins) {
    //             q_robot_temp.push_back(q_resume_c);
    //             t_robot_temp.push_back(t_resume);
    //         }
    //         break;
    //     }
// 
    //     // Reference times must come from the current sparse waypoint list; a
    //     // separate copy can get out of sync once waypoints are inserted.
    //     const double t_ref = t_robot[i];
    //     if (i == ins) {
    //         t_gap = t_resume + computeAddedTime(q_robot[i], q_resume_c) - t_ref;
    //         q_robot_temp.push_back(q_resume_c);
    //         t_robot_temp.push_back(t_resume);
    //     }
// 
    //     if (i < ins) t_robot_temp.push_back(t_robot[i]);
    //     else t_robot_temp.push_back(t_ref + t_gap);
    //     q_robot_temp.push_back(q_robot[i]);
    // }


    // std::cout << "t_data (size " << t_data.size() << "):\n";
    // for (size_t i = 0; i < t_data.size(); ++i) {
    //     std::cout << "  [" << i << "] " << t_data[i] << "\n";
    // }


    double t_gap = 0.0;
    for (size_t i = 0; i <= q_robot.size(); ++i) {
        double t_ref = t_data[t_data.size() - (q_robot.size() - i)];
        if (i == ins) {
            t_gap = t_resume + computeAddedTime(q_robot[i], q_resume_c) - t_ref;
            q_robot_temp.push_back(q_resume_c);
            t_robot_temp.push_back(t_resume);
        }

        if (i == q_robot.size()) break;
        i < ins ? t_robot_temp.push_back(t_robot[i]) : t_robot_temp.push_back(t_ref + t_gap);
        q_robot_temp.push_back(q_robot[i]);
    }

    

    q_robot = q_robot_temp;
    t_robot = t_robot_temp;
    t_data = t_robot;




    // std::cout << "q_robot (size " << q_robot.size() << "):\n";
    // for (size_t i = 0; i < q_robot.size(); ++i) {
    //     std::cout << "  [" << i << "] " << q_robot[i].transpose() << "\n";
    // }
// 
    // std::cout << "t_data (size " << t_data.size() << "):\n";
    // for (size_t i = 0; i < t_data.size(); ++i) {
    //     std::cout << "  [" << i << "] " << t_data[i] << "\n";
    // }




    // Derivatives are re-estimated after the insertion. The resume state is
    // forced on the new waypoint so both adjacent segments share exactly the
    // same qd/qdd and the acceleration profile stays continuous.
    WaypointDerivatives deriv = estimate_waypoint_derivatives(q_robot, t_robot);
    if (ins < deriv.qd.size()) {
        deriv.qd[ins] = qd_resume_c;
        deriv.qdd[ins] = qdd_resume_c;
        clamp_derivatives(deriv.qd[ins], deriv.qdd[ins]);
    }

    // ── Partial segment assembly ────────────────────────────────────────────
    // The waypoints before the resume point are unchanged, so the samples of
    // the trajectory leading up to them are kept. Only the segment that ends
    // at the resume point (ins - 1) and the following ones are rebuilt, starting
    // from the insertion index. The first rebuilt segment starts from the
    // current velocity and acceleration instead of a steady status.
    const size_t first_seg = ins > 0 ? ins - 1 : 0;
    const size_t keep = truncate_trajectory(traj, sampled_prefix(t_robot, first_seg, dt));
    // Align the dense samples with the re-timed sparse waypoint clock so the
    // next restart finds the correct insertion segment.
    double t = t_robot[first_seg] / dt;

    for (size_t i = first_seg; i + 1 < q_robot.size(); ++i) {
        const double t_end = t_robot[i + 1] - t_robot[i];
        if (t_end <= 0.0) {
            // A segment with no duration carries no motion: skip it instead of
            // building a degenerate polynomial (which would divide by zero).
            std::cout << "Skipping segment " << i << ": its duration is not positive"
                      << std::endl;
            continue;
        }
        build_p2p_traj(q_robot[i], q_robot[i + 1], nullptr, traj, t_end, t, robot, dt,
                       deriv.qd[i], deriv.qdd[i], deriv.qd[i + 1], deriv.qdd[i + 1]);
    }
}

