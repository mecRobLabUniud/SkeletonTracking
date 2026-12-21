/*
░▀█▀░█▀█░█▀▀░█░█░░░█▀▀░█▀█░█▄█░█▄█░█▀█░█▀█
░░█░░█▀█░▀▀█░█▀▄░░░█░░░█░█░█░█░█░█░█░█░█░█
░░▀░░▀░▀░▀▀▀░▀░▀░░░▀▀▀░▀▀▀░▀░▀░▀░▀░▀▀▀░▀░▀

task_common.hpp - Shared task parameters and helpers used by the three robot
control cores.
*/

#pragma once

#include <string>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <vector>

#include <Eigen/Dense>

#include "data_transmitter.hpp"
#include "logs.hpp"
#include "utils.hpp"
#include "skeleton.hpp"
#include "robot_model.hpp"

// ─────────────────────────────────────────────────────────────────────────────
// Shared task parameters (identical across main_SSM, main_SSMPFL,
// main_SSMPFLescape)
// ─────────────────────────────────────────────────────────────────────────────
constexpr double rate_hz = 60.0;
constexpr double dt = 1.0 / rate_hz;
constexpr double timer_sec = 60.0;  // seconds, total task duration
constexpr double WORKSPACE_RADIUS = 0.9;      // meters, from robot base
constexpr double ROBOT_ACTIVE_VEL_THRESH = 0.01;  // rad/s (joint velocity norm)
constexpr double IDLE_DEBOUNCE_SEC = 0.2;

// ─────────────────────────────────────────────────────────────────────────────
// Commit a still-open idle streak once the robot starts moving again, or after
// the whole task has finished.
// ─────────────────────────────────────────────────────────────────────────────
inline void flushIdleStreak() {
    if (g_idle_streak_duration >= IDLE_DEBOUNCE_SEC) {
        g_idle_time += g_idle_streak_duration;
    }
    g_idle_streak_duration = 0.0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Write the task metrics (T-TIME / R-IDLE / C-ACT-WS / R-STOPS) to disk
// ─────────────────────────────────────────────────────────────────────────────
inline void writeMetricsFile(const std::string& pathname) {
    double t_time    = g_t_log;
    double idle_time = g_idle_time;
    double conc_time = g_concurrent_time;
    double conc_ws_time = g_concurrent_ws_time;
    double ws_time   = g_ws_time;
    int    stops     = g_stop_count.load();

    double r_idle_pct   = (t_time > 0.0) ? (idle_time / t_time) * 100.0 : 0.0;
    double c_act_pct = (t_time > 0.0) ? (conc_time / t_time) * 100.0 : 0.0;
    double c_act_ws_pct = (ws_time > 0.0) ? (conc_ws_time / ws_time) * 100.0 : 0.0;

    std::ofstream out(pathname + "metrics.txt");
    out << "T-TIME (s)      : " << t_time      << "\n";
    out << "R-IDLE (%)      : " << r_idle_pct   << "\n";
    out << "C-ACT (%)       : " << c_act_pct << "\n";
    out << "C-ACT-WS (%)    : " << c_act_ws_pct << "\n";
    out << "R-STOPS (count) : " << stops        << "\n";
    out.close();

    std::cout << "\n===== Task metrics =====\n";
    std::cout << "T-TIME:   " << t_time      << " s\n";
    std::cout << "R-IDLE:   " << r_idle_pct   << " %\n";
    std::cout << "C-ACT:    " << c_act_pct << " %\n";
    std::cout << "C-ACT-WS: " << c_act_ws_pct << " %\n";
    std::cout << "R-STOPS:  " << stops        << "\n";
    std::cout << "Saved to " << pathname << "metrics.txt\n";
}

// ─────────────────────────────────────────────────────────────────────────────
// Receive the merged skeleton published by data_merging.py
//
// The receive blocks until a message arrives; an empty vector is returned
// only if the message carries no skeleton at all.
// ─────────────────────────────────────────────────────────────────────────────
inline Skeleton receiveSkeleton(DataTransmitter& tx) {
    const std::vector<nlohmann::json> data = tx.receive_data();
    if (data.empty()) return {};
    return json_to_keypoints(data[0]);
}

// ─────────────────────────────────────────────────────────────────────────────
// True when at least one valid skeleton point lies inside the robot workspace
// ─────────────────────────────────────────────────────────────────────────────
inline bool humanInWorkspace(const Skeleton& skeleton) {
    for (const auto& p : skeleton) {
        if (p.hasNaN()) continue;
        if (p.norm() < WORKSPACE_RADIUS) return true;
    }
    return false;
}

// ─────────────────────────────────────────────────────────────────────────────
// Euclidean distance from point p to the segment a-b
// ─────────────────────────────────────────────────────────────────────────────
inline double PointSegmentDistance(const Eigen::Vector3d& p, const Eigen::Vector3d& a,
                                    const Eigen::Vector3d& b) {
    const Eigen::Vector3d ab = b - a;
    const double len2 = ab.squaredNorm();
    double t = len2 > 1e-12 ? (p - a).dot(ab) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return (p - (a + t * ab)).norm();
}

// ─────────────────────────────────────────────────────────────────────────────
// Return true when clearance between the obstacle point and the robot links is
// maintained along the given configuration
// ─────────────────────────────────────────────────────────────────────────────
inline bool CollisionFree(const RobotModel& robot, const Eigen::VectorXd& q,
                          const Eigen::Vector3d& p, double clearance) {
    static const char* kLinks[] = {"panda_link1", "panda_link2", "panda_link3",
                                    "panda_link4", "panda_link5", "panda_link6",
                                    "panda_link7", "panda_link8"};
    robot.ComputeFK(q);
    Eigen::Vector3d prev = Eigen::Vector3d::Zero();
    for (const char* name : kLinks) {
        const Eigen::Vector3d cur = robot.GetJointPose(name).translation();
        if (PointSegmentDistance(p, prev, cur) < clearance) return false;
        prev = cur;
    }
    return true;
}
