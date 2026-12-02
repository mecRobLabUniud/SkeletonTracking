/*
░█▄█░█▀█░▀█▀░█▀█░░░░░█▀▀░█▀▀░█▄█░█▀█░█▀▀░█░░░█▀▀░█▀▀░█▀▀░█▀█░█▀█░█▀▀
░█░█░█▀█░░█░░█░█░░░░░▀▀█░▀▀█░█░█░█▀▀░█▀▀░█░░░█▀▀░▀▀█░█░░░█▀█░█▀▀░█▀▀
░▀░▀░▀░▀░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀░░░▀░░░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀░▀░▀░░░▀▀▀

main_SSMPFLescape.cpp - SSM+PFL with escape main: solves the QP at each step to re-plan the robot motion away from the human.
*/

#include <chrono>
#include <cstdio>
#include <thread>
#include <iostream>
#include <string>
#include <vector>
#include <array>
#include <charconv>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <optional>
#include <omp.h>
#include <Eigen/Dense>

#include "trajectory_utils.hpp"
#include "data_transmitter.hpp"
#include "utils.hpp"
#include "robot_model.hpp"
#include "min_distance_calculation.hpp"
#include "project_root.hpp"
#include "robot_capsules.hpp"
#include "logs.hpp"
#include "core.hpp"


// ── Parameters ──────────────────────────────────────────────────────────────
const double rate_hz = 60.0;
const double dt = 1.0 / rate_hz;
const double stopping_time = 0.25;
const double velocity_PFL = 0.4;
const double pause_after_collision = 0.5;
// Resume hysteresis: a few safe samples outweigh occasional unsafe ones, so
// the state does not flicker while the human is close to the robot.
constexpr int resume_score_target = 5;
constexpr int resume_unsafe_penalty = 2;
std::vector<double> rh = {{0.16, 0.06, 0.06, 0.06, 0.06, 0.06, 0.06, 0.1, 0.1, 0.16, 0.15}};
const double rv = 0.085;
constexpr double WORKSPACE_RADIUS          = 0.9;  // meters, from robot base
constexpr double ROBOT_ACTIVE_VEL_THRESH   = 0.05;  // rad/s (joint velocity norm)
constexpr double IDLE_DEBOUNCE_SEC         = 0.2;
constexpr double GAP_THRESH = 0.03;
bool limited = false;

// ─────────────────────────────────────────────────────────────────────────────
// Commit a still-open idle streak once the robot starts moving again, or after
// the whole task has finished.
// ─────────────────────────────────────────────────────────────────────────────
static void flushIdleStreak() {
    if (g_idle_streak_duration >= IDLE_DEBOUNCE_SEC) {
        g_idle_time += g_idle_streak_duration;
    }
    g_idle_streak_duration = 0.0;
}

// ─────────────────────────────────────────────────────────────────────────────
// Write the task metrics (T-TIME / R-IDLE / C-ACT-WS / R-STOPS) to disk
// ─────────────────────────────────────────────────────────────────────────────
static void writeMetricsFile(const std::string& pathname) {
    double t_time    = g_t_log;
    double idle_time = g_idle_time;
    double conc_time = g_concurrent_ws_time;
    int    stops     = g_stop_count.load();

    double r_idle_pct   = (t_time > 0.0) ? (idle_time / t_time) * 100.0 : 0.0;
    double c_act_ws_pct = (t_time > 0.0) ? (conc_time / t_time) * 100.0 : 0.0;

    std::ofstream out(pathname + "metrics.txt");
    out << "T-TIME (s)      : " << t_time      << "\n";
    out << "R-IDLE (%)      : " << r_idle_pct   << "\n";
    out << "C-ACT-WS (%)    : " << c_act_ws_pct << "\n";
    out << "R-STOPS (count) : " << stops        << "\n";
    out.close();

    std::cout << "\n===== Task metrics =====\n";
    std::cout << "T-TIME:   " << t_time      << " s\n";
    std::cout << "R-IDLE:   " << r_idle_pct   << " %\n";
    std::cout << "C-ACT-WS: " << c_act_ws_pct << " %\n";
    std::cout << "R-STOPS:  " << stops        << "\n";
    std::cout << "Saved to " << pathname << "metrics.txt\n";
}


// ─────────────────────────────────────────────────────────────────────────────
// Euclidean distance from point p to the segment a-b
// ─────────────────────────────────────────────────────────────────────────────
static double PointSegmentDistance(const Eigen::Vector3d& p, const Eigen::Vector3d& a,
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
bool CollisionFree(const RobotModel& robot, const Eigen::VectorXd& q,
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


// ─────────────────────────────────────────────────────────────────────────────
// Receive the merged skeleton published by data_merging.py
//
// The receive blocks until a message arrives; an empty vector is returned
// only if the message carries no skeleton at all.
// ─────────────────────────────────────────────────────────────────────────────
static std::vector<Eigen::Vector3d> receiveSkeleton(DataTransmitter& tx) {
    const std::vector<nlohmann::json> data = tx.receive_data();
    if (data.empty()) return {};
    return json_to_keypoints(data[0]);
}


// ─────────────────────────────────────────────────────────────────────────────
// True when at least one valid skeleton point lies inside the robot workspace
// ─────────────────────────────────────────────────────────────────────────────
static bool humanInWorkspace(const Skeleton& skeleton) {
    for (const auto& p : skeleton) {
        if (p.hasNaN()) continue;
        if (p.norm() < WORKSPACE_RADIUS) return true;
    }
    return false;
}


// ─────────────────────────────────────────────────────────────────────────────
// Run the simulated tracking task for the given trajectory index and working
// directory
// ─────────────────────────────────────────────────────────────────────────────
int execute_task (int n_traj, const std::filesystem::path& root) {
    const std::filesystem::path urdf = root / "src" / "urdf" / "panda.urdf";
    if (!std::filesystem::exists(urdf)) {
        throw std::runtime_error("URDF not found: " + urdf.string());
    }
    RobotModel robot(urdf.string());

    // ── Data transmitters ───────────────────────────────────────────────────
    std::vector<std::unique_ptr<DataTransmitter>> transmitters;
    transmitters.reserve(3);
    transmitters.push_back(std::make_unique<DataTransmitter>(DataTransmitter::Mode::Receiver, 10, "MERGED", 6000, false));
    transmitters.push_back(std::make_unique<DataTransmitter>(DataTransmitter::Mode::Sender, 12, "ROBOT"));
    transmitters.push_back(std::make_unique<DataTransmitter>(DataTransmitter::Mode::Sender, 14, "TRAJDATA"));

    // ── Delay for loading the web interface ─────────────────────────────────
    std::this_thread::sleep_for(std::chrono::seconds(5));

    // The trajectory is read from src/trajectories/test<N>/: the waypoints can
    // be given in Cartesian coordinates (p_ref.csv) or in joint coordinates
    // (q_ref.csv), and the cumulative times (t_ref.csv) give the duration of
    // every segment.
    const std::filesystem::path traj_dir =
        root / "src" / "trajectories" / ("test" + std::to_string(n_traj));

    Trajectory nominal_traj;
    try {
        nominal_traj = load_trajectory(robot, root.string() + "/", n_traj, dt);
    } catch (const std::exception& e) {
        std::cerr << "Cannot load the nominal trajectory from " << traj_dir << ": "
                  << e.what() << "\n";
        return 1;
    }

    if (nominal_traj.wp.size() < 2 || nominal_traj.wp.empty()) {
        std::cerr << "The nominal trajectory in " << traj_dir << " is empty\n";
        return 1;
    }

    // ── PFL, SSM and escape trajectory simulation ────────────────────────────────
    Trajectory real_traj;
    real_traj.status.push_back("running");
    real_traj.wp.push_back({nominal_traj.wp[0].q,
                            nominal_traj.wp[0].qd,
                            Eigen::VectorXd::Zero(7),
                            nominal_traj.wp[0].p,
                            nominal_traj.wp[0].pd,
                            nominal_traj.wp[0].timestamp});
    Waypoint waypoint;

    int r = 1;
    int kNumKeypoints = 11;

    // The first frame is awaited here, so that the velocity of the obstacles is
    // computed between two consecutive frames from the very first step.
    // The first frame may take a while to arrive (the vision pipeline has to
    // start up), the following ones only have to keep the stream alive.
    transmitters[0]->set_receive_timeout(10000);
    std::vector<Eigen::Vector3d> skeleton = receiveSkeleton(*transmitters[0]);
    if (skeleton.empty()) {
        throw std::runtime_error(
            "No merged skeleton received: is scripts/data_merging.py running?");
    }
    transmitters[0]->set_receive_timeout(1000);
    std::vector<Eigen::Vector3d> skeleton_prev = skeleton;

    // ── HR clearance calculation ─────────────────────────────────────────────────
    std::vector<double> HR_clearance(rh.size());
    std::transform(rh.begin(), rh.end(), HR_clearance.begin(),
                [](double a) { return a + rv; });


    // ── Logging ──────────────────────────────────────────────────────────────────
    const std::filesystem::path logs_dir = root / "logs" / "SSMPFLescape";
    std::string pathname = logs_dir.string() + "/";
    resetMetrics();  // fresh T-TIME / R-IDLE / C-ACT-WS / R-STOPS status for this task
    {
        std::error_code ec;
        std::filesystem::create_directories(logs_dir, ec);
        if (ec) {
            std::cerr << "executeTask: WARNING could not create '" << logs_dir
                    << "': " << ec.message() << "\n";
        }
    }
    
    std::ofstream outfile_dist(pathname + "distance.xml");
    std::ofstream outfile_q(pathname + "q.xml");
    std::ofstream outfile_qd(pathname + "qd.xml");
    std::ofstream outfile_qdd(pathname + "qdd.xml");
    std::ofstream outfile_p(pathname + "p.xml");
    std::ofstream outfile_pd(pathname + "pd.xml");

    outfile_dist << "<distance>\n";
    outfile_q << "<q>\n";
    outfile_qd << "<qd>\n";
    outfile_qdd << "<qdd>\n";
    outfile_p << "<p>\n";
    outfile_pd << "<pd>\n";
    std::cout << "Outfiles initiated\n";

    std::thread logger_thread(loggerThread, std::ref(outfile_dist), std::ref(outfile_q), std::ref(outfile_qd), std::ref(outfile_qdd),
                                std::ref(outfile_p), std::ref(outfile_pd));

    // ── Starting main loop ───────────────────────────────────────────────────────
    const int period_ms = static_cast<int>(dt*1000.0);
    auto next_time = std::chrono::steady_clock::now();
    const int n_steps = static_cast<int>(nominal_traj.wp.size());
    // for (int i = 0; i <= n_steps-1; ++i) {
    // Map the string status to a code usable in a switch statusment.
    const auto status_code = [](const std::string& s) -> int {
        if (s == "running")  return 0;
        if (s == "limited")  return 1;
        if (s == "collision") return 2;
        return -1;
    };
    // After a rebuild, the sample indices of nominal_traj.wp change. Find the
    // sample that matches the current robot state so playback can continue
    // from that pose instead of jumping to an unrelated index.
    const auto matching_sample_index = [](const Trajectory& traj,
                                          const Eigen::VectorXd& q,
                                          const Eigen::VectorXd& qd,
                                          size_t hint) -> size_t {
        if (traj.wp.empty()) return 0;
        const auto cost = [&](size_t j) {
            return (traj.wp[j].q - q).squaredNorm() +
                   0.01 * (traj.wp[j].qd - qd).squaredNorm();
        };
        size_t best = std::min(hint, traj.wp.size() - 1);
        double best_cost = cost(best);
        for (size_t j = 0; j < traj.wp.size(); ++j) {
            const double c = cost(j);
            if (c < best_cost) {
                best_cost = c;
                best = j;
            }
        }
        return best;
    };

    std::string last_status;
    int resume_score = 0;
    int i = 0;
    std::vector<bool> exitflag_hist;
    while (true) {
        if (r >= static_cast<int>(nominal_traj.wp.size())) break;

        const std::vector<Eigen::Vector3d> skeleton_new = receiveSkeleton(*transmitters[0]);
        if (!skeleton_new.empty()) {
            skeleton = skeleton_new;
        }

        // Index of the sample of the nominal trajectory that is being tracked.
        // It is clamped, so that the last sample is never read out of range.
        size_t r_idx = std::min<size_t>(static_cast<size_t>(std::max(r, 0)),
                                        nominal_traj.wp.size() - 1);
    
        // ── Construction of obstacle and velocity term vectors ───────────────────────
        std::vector<Eigen::Vector3d> ro_vec;
        std::vector<Eigen::Vector3d> vo_vec;
        std::vector<double> delta_vec;

        // A frame can hold fewer keypoints than expected: only the ones
        // that are present in both the current and the previous frame are
        // used as obstacles.
        const int n_keypoints = std::min<int>(kNumKeypoints,
                            std::min<int>(skeleton.size(), skeleton_prev.size()));
        for (int j = 0; j < n_keypoints; j++) {
            if (skeleton[j].hasNaN() || skeleton_prev[j].hasNaN()) {
                continue;
            }
            ro_vec.push_back(skeleton[j]);
            const Eigen::Vector3d v_o = (skeleton[j] - skeleton_prev[j]) / dt;
            vo_vec.push_back(v_o);
            delta_vec.push_back(-(-(HR_clearance[j] + v_o.norm() * stopping_time) / stopping_time + velocity_PFL) * stopping_time);
        }

        

        // ── Core SSM, PFL and escape trajectory computation ──────────────────────────
        std::optional<DistanceResult> closest = human_to_robot_distance(skeleton, robot, real_traj.wp[i].q);

        SSMPFLResult res = SSMPFLescape(robot, dt, stopping_time, real_traj.wp[i].q, real_traj.wp[i].qd,
                                nominal_traj.wp[r_idx].p, nominal_traj.wp[r_idx].pd, nominal_traj.wp[r_idx].q,
                                real_traj.wp[i].qdd, ro_vec, vo_vec, delta_vec);

        exitflag_hist.push_back(res.exitflag);

        const bool collision = closest &&
                               closest->length <= HR_clearance[closest->ind_h];

        const bool recent_safe = res.exitflag ||
                                 (exitflag_hist.size() >= 2 &&
                                  exitflag_hist[exitflag_hist.size() - 2]);
        std::string status = collision ? "collision"
                                       : (recent_safe ? "running" : "limited");

        if (limited && !collision) {
            resume_score += res.exitflag ? 1 : -resume_unsafe_penalty;
            resume_score = std::clamp(resume_score, -resume_score_target,
                                      resume_score_target);
            status = (resume_score >= resume_score_target) ? "running" : "limited";
        }
        else {
            resume_score = 0;
        }

        // ── Plays one waypoint at time ───────────────────────────────────────
        const auto play_sample = [&](const Waypoint& waypoint,
                                     const DistanceResult& dist,
                                     const std::string& sample_status) {
            real_traj.wp.push_back(waypoint);
            real_traj.status.push_back(sample_status);

            LogSample s;
            s.t = g_t_log;
            for (int j = 0; j < 7; ++j) {
                s.q[j] = real_traj.wp[i].q[j];
                s.qd[j] = real_traj.wp[i].qd[j];
                s.qdd[j] = real_traj.wp[i].qdd[j];
            }
            for (int j = 0; j < 3; ++j) {
                s.p[j] = real_traj.wp[i].p[j];
                s.pd[j] = real_traj.wp[i].pd[j];
            }
            s.distance = dist;
            log_queue.push(s);

            skeleton_prev = skeleton;

            g_t_log += dt;

            // ── Publish robot status, obstacle distance and trajectory ───
            const Eigen::VectorXd& q_now = real_traj.wp[i + 1].q;
            const Eigen::VectorXd& qd_now = real_traj.wp[i + 1].qd;
            const Eigen::VectorXd& qdd_now = real_traj.wp[i + 1].qdd;
            const std::array<std::array<double, 3>, 8> caps = robotCapsulePoints(robot, q_now);

            nlohmann::json points = nlohmann::json::array();
            for (const auto& p : caps) {
                points.push_back(nlohmann::json::array({p[0], p[1], p[2]}));
            }
            nlohmann::json radii_json = nlohmann::json::array();
            for (const double radius : ROBOT_CAPSULE_RADII) {
                radii_json.push_back(radius);
            }
            nlohmann::json q_json = nlohmann::json::array();
            for (int j = 0; j < q_now.size(); ++j) q_json.push_back(q_now(j));
            nlohmann::json qd_json = nlohmann::json::array();
            for (int j = 0; j < qd_now.size(); ++j) qd_json.push_back(qd_now(j));
            nlohmann::json qdd_json = nlohmann::json::array();
            for (int j = 0; j < qdd_now.size(); ++j) qdd_json.push_back(qd_now(j));

            std::vector<nlohmann::json> payload;
            payload.push_back(points);
            payload.push_back(radii_json);
            payload.push_back(q_json);
            payload.push_back(qd_json);
            payload.push_back(qdd_json);
            transmitters[1]->send_data(payload);

            payload.clear();
            payload.push_back(std::vector<double>(nominal_traj.wp[r_idx].p.data(), nominal_traj.wp[r_idx].p.data() + nominal_traj.wp[r_idx].p.size()));
            payload.push_back(std::vector<double>(waypoint.p.data(), waypoint.p.data() + waypoint.p.size()));
            payload.push_back(sample_status == "collision");
            payload.push_back(sample_status);
            transmitters[2]->send_data(payload);

            next_time += std::chrono::milliseconds(period_ms);
            std::this_thread::sleep_until(next_time);
        };



        // ── Trajectory status update ────────────────────────────────────
        size_t slowdown_end = 0;
        if (status == "limited" && last_status != "limited") {
            g_stop_count.fetch_add(1); 
            if (!limited) {
                std::cout << "slow_down_trajectory" << std::endl;
                const Eigen::VectorXd q_stop = nominal_traj.wp[r_idx].q;
                const Eigen::VectorXd qd_stop = nominal_traj.wp[r_idx].qd;
                const Eigen::VectorXd qdd_stop = nominal_traj.wp[r_idx].qdd;
                slowdown_end = slow_down_trajctory(nominal_traj, robot,
                                                    q_stop, qd_stop, qdd_stop,
                                                    r_idx*dt, stopping_time,
                                                    dt, velocity_PFL);
                r = static_cast<int>(matching_sample_index(nominal_traj, q_stop, qd_stop, r_idx));
            }
            limited = true;
        }
        else if (status == "running" && last_status == "collision") {
            const Eigen::VectorXd q_cur = real_traj.wp[i].q;
            const Eigen::VectorXd zero = Eigen::VectorXd::Zero(7);
            restart_trajectory(nominal_traj, robot,
                                q_cur, zero, zero,
                                nominal_traj.wp[r_idx].timestamp, dt);
            r = static_cast<int>(matching_sample_index(nominal_traj, q_cur, zero, r_idx)) + 1;
            r_idx = std::min<size_t>(static_cast<size_t>(std::max(r, 0)),
                                     nominal_traj.wp.size() - 1);
            limited = false;  // nominal-speed motion has been rebuilt
        }
        else if (status == "running" && last_status == "limited") {
            if (limited) {
                std::cout << "restart_trajectory" << std::endl;
                const Waypoint& current = real_traj.wp[i];

                restart_trajectory(nominal_traj, robot,
                                   current.q, current.qd, current.qdd,
                                   current.timestamp, dt);

                r = static_cast<int>(matching_sample_index(nominal_traj,
                                                           current.q, current.qd, r)) + 1;
                r_idx = std::min<size_t>(static_cast<size_t>(std::max(r, 0)),
                                         nominal_traj.wp.size() - 1);
                limited = false;
                resume_score = 0;
            }
        }    
        
        
        auto gap = (real_traj.wp[i].q - nominal_traj.wp[r_idx].q).norm();
        
        std::cout << "r = " << r << " - " << "gap = " << gap 
        << " - " << "resume_score = " << resume_score 
        << " - " << "limited = " << limited 
        << " - " << "status = " << status << std::endl;
        

        // ── State machine ───────────────────────────────────────────────
        switch (status_code(status)) {
            case 0:  {
                if (status != last_status) std::cout << "[STATE] running" << std::endl; 

                waypoint = nominal_traj.wp[r_idx];
                play_sample(waypoint, *closest, status);
                ++i; ++r;
                break;
            }
            case 1:  {
                if (status != last_status) std::cout << "[STATE] limited" << std::endl; 

                if (r < static_cast<int>(nominal_traj.wp.size())) {
                    waypoint = nominal_traj.wp[r];
                    play_sample(waypoint, *closest, status);
                    ++i; ++r;
                }
                break;
            }
            case 2:  {
                if (status != last_status) std::cout << "[STATE] collision" << std::endl; 
                waypoint = {nominal_traj.wp[r_idx].q, 
                            Eigen::VectorXd::Zero(7),
                            Eigen::VectorXd::Zero(7),
                            nominal_traj.wp[r_idx].p, 
                            Eigen::Vector3d::Zero(),
                            g_t_log};
                play_sample(waypoint, *closest, status);
                ++i;
                break;
            }
            default: std::cout << "[STATE] unknown (" << status << ")" << std::endl; break;
        }
        last_status = status;








        
        /*size_t slowdown_end = 0;
        if (status == "limited" && last_status != "limited") {
            g_stop_count.fetch_add(1);  // R-STOPS: a genuine safety stop is triggered
            if (!limited) {
                std::cout << "slow_down_trajectory" << std::endl;
                const Waypoint& current = real_traj.wp[i];

                std::cout << "size = " << nominal_traj.wp.size() << " - " << "r_idx = " << r_idx << std::endl;

                slowdown_end = slow_down_trajctory(nominal_traj, robot,
                                                    current.q, current.qd, current.qdd,
                                                    r_idx*dt, stopping_time,
                                                    dt, velocity_PFL);
                // r = static_cast<int>(matching_sample_index(nominal_traj, current.q, current.qd, r_idx));
            }
            limited = true;
        }
        else if (status == "running" && last_status == "collision") {
            const Waypoint& current = real_traj.wp[i];

            std::cout << "size = " << nominal_traj.wp.size() << " - " << "r_idx = " << r_idx << std::endl;

            restart_trajectory(nominal_traj, robot,
                                   current.q, current.qd, current.qdd,
                                   current.timestamp, dt);
            // r = static_cast<int>(matching_sample_index(nominal_traj, q_cur, zero, r_idx));
            // r_idx = std::min<size_t>(static_cast<size_t>(std::max(r, 0)),
            //                          nominal_traj.wp.size() - 1);
            limited = false;  // nominal-speed motion has been rebuilt
        }
        else if (status == "running" && last_status == "limited") {
            if (limited) {
                std::cout << "restart_trajectory" << std::endl;
                const Waypoint& current = real_traj.wp[i];

                std::cout << "size = " << nominal_traj.wp.size() << " - " << "r_idx = " << r_idx << std::endl;

                restart_trajectory(nominal_traj, robot,
                                   current.q, current.qd, current.qdd,
                                   current.timestamp, dt);

                // r = static_cast<int>(matching_sample_index(nominal_traj,
                //                                 current.q, current.qd, r_idx));
                // r_idx = std::min<size_t>(static_cast<size_t>(std::max(r, 0)),
                //                          nominal_traj.wp.size() - 1);
                limited = false;
                resume_score = 0;
            }
        }

        
        
        // std::cout << "r = " << r << std::endl;
        // std::cout << "size = " << nominal_traj.wp.size() << std::endl;
        // std::cout << "r_idx = " << r_idx << std::endl;
        // std::cout << "real_traj = " << real_traj.wp[i].q.transpose() << std::endl;
        // std::cout << "nominal_traj = " << nominal_traj.wp[r_idx].q.transpose() << std::endl;
        

        auto gap = (real_traj.wp[i].q - nominal_traj.wp[r_idx].q).norm();
        
        std::cout << "r = " << r << " - " << "gap = " << gap 
        << " - " << "resume_score = " << resume_score 
        << " - " << "limited = " << limited 
        << " - " << "status = " << status << std::endl;


        // std::cout << "gap = " << gap << " - " << "r = " << r << " - " << "r_idx = " << r_idx << std::endl;

        // ── State machine ───────────────────────────────────────────────
        switch (status_code(status)) {
            case 0:  {
                if (status != last_status) std::cout << "[STATE] running" << std::endl; 

                waypoint = {res.q_next, res.qd_next, res.qdd_next, res.p_next, res.pd_next, g_t_log};
                play_sample(waypoint, *closest, status);
                ++i; ++r;
                break;
            }
            case 1:  {
                if (status != last_status) std::cout << "[STATE] limited" << std::endl;

                waypoint = {res.q_next, res.qd_next, res.qdd_next, res.p_next, res.pd_next, g_t_log};
                play_sample(waypoint, *closest, status);
                ++i; ++r;
                break;
            }
            case 2:  {
                if (status != last_status) std::cout << "[STATE] collision" << std::endl;
                
                const Waypoint& current = real_traj.wp[i];
                waypoint = {current.q,
                            Eigen::VectorXd::Zero(7),
                            Eigen::VectorXd::Zero(7),
                            current.p,
                            Eigen::Vector3d::Zero(),
                            g_t_log};
                play_sample(waypoint, *closest, status);
                ++i;
                break;
            }
            default: std::cout << "[STATE] unknown (" << status << ")" << std::endl; break;
        }
        last_status = status;*/

        // ── C-ACT-WS / R-IDLE bookkeeping ────────────────────────────────────
        const bool robot_active = real_traj.wp[r_idx].qd.norm() > ROBOT_ACTIVE_VEL_THRESH;
        if (robot_active && humanInWorkspace(skeleton)) {
            g_concurrent_ws_time += dt;
        }
        if (robot_active) {
            flushIdleStreak();
        } else {
            g_idle_streak_duration += dt;
        }
    }

    std::cout << "\n── Task completed ──────────────────────────────────────────────\n";
    trajectory_done.store(true);
    logger_thread.join();

    outfile_dist << "</distance>\n";
    outfile_q << "</q>\n";
    outfile_qd << "</qd>\n";
    outfile_qdd << "</qdd>\n";
    outfile_p << "</p>\n";
    outfile_pd << "</pd>\n";
    outfile_dist.close();
    outfile_q.close();
    outfile_qd.close();
    outfile_qdd.close();
    outfile_p.close();
    outfile_pd.close();

    flushIdleStreak();
    writeMetricsFile(pathname);

    return 0;
}


// ─────────────────────────────────────────────────────────────────────────────
// Entry point: parse the trajectory index and working directory, then run the
// task
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
    // ── Command line: <trajectory index> [repository root] ──────────────────
    int n_traj = -1;
    std::string root_arg;
    if (argc > 1) {
        try {
            std::string arg(argv[1]);
            const char* begin = arg.data();
            const char* end   = arg.data() + arg.size();
            auto [ptr, ec] = std::from_chars(begin, end, n_traj);
            if (ec != std::errc{} || ptr != end || n_traj < 0)
                throw 1;
        }
        catch (int) {
            std::cerr << "Error: the trajectory index must be a valid non-negative integer."
                      << std::endl;
            return 1;
        }
    }
    else {
        std::cerr << "Error: the trajectory index is required "
                     "(usage: " << argv[0] << " <traj_index> [repo_dir])." << std::endl;
        return 1;
    }
    if (argc > 2) root_arg = argv[2];

    const std::filesystem::path root = findProjectRoot(root_arg);

    try {
        if (execute_task(n_traj, root)) return 1;
    }
    catch (const std::exception& e) {
        // Anything unexpected exits cleanly with a clear message, instead of
        // terminating the process with a core dump.
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    printf("Exiting cleanly...\n");

    return 0;
}
