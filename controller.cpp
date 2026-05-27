/**
 * @file controller.cpp
 * @brief Rizon4s basketball throw controller.
 *
 * State machine:
 *
 *  POSTURE      – Move arm to a neutral "ready" configuration using low-gain
 *                 joint-space PD control.
 *
 *  WINDUP       – Move arm to throwing wind-up position (arm back, elbow bent).
 *                 Ball is still gripped by simviz.
 *
 *  THROW        – Apply high-gain position control toward the follow-through
 *                 target. This rapid motion generates the end-effector velocity
 *                 needed to reach the hoop.
 *
 *  RELEASE      – On each step, check:
 *                   • EE speed  > RELEASE_SPEED_MIN  (m/s)
 *                   • EE launch angle in [RELEASE_ANGLE_MIN, RELEASE_ANGLE_MAX] (°)
 *                 When both conditions met, send BALL_RELEASE_KEY = "1" to simviz.
 *                 simviz teleports ball velocity to EE velocity and frees it.
 *
 *  FOLLOWTHROUGH – Continue arm motion toward follow-through target. Arm slows
 *                  naturally via PD damping.
 *
 *  DONE         – Hold final configuration. Gravity compensation only.
 *
 * ── Projectile-motion calculation ────────────────────────────────────────────
 * Release point ≈ (0.90, 0, 2.10) m  (estimated EE position during throw)
 * Hoop centre   = (4.00, 0, 3.05) m
 * Δx = 3.10 m,  Δz = 0.95 m
 *
 * For launch angle θ = 50° from horizontal:
 *   v² = g·Δx² / (2·cos²θ·(Δx·tanθ − Δz))
 *      = 9.81·9.61 / (2·0.413·(3.10·1.192 − 0.95))
 *      = 94.3 / (0.826·2.745)
 *      = 94.3 / 2.268 ≈ 41.6
 *   v  ≈ 6.45 m/s
 *
 * The arm, swinging through THROW, should reach ≈ 6–7 m/s at the release point.
 * ─────────────────────────────────────────────────────────────────────────────
 */

#include <signal.h>
#include <fstream>
#include <iostream>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>
#include <ctime>
#include <algorithm>

#include "SaiModel.h"
#include "SaiPrimitives.h"
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"

#include "redis_keys.h"

using namespace std;
using namespace Eigen;
using namespace SaiPrimitives;
namespace fs = std::filesystem;

static const string RELEASE_TRIGGER_KEY  = BALL_RELEASE_KEY;
static const string RELEASE_POSITION_KEY = "sai::sim::basketball::release_position";
static const string RELEASE_VELOCITY_KEY = "sai::sim::basketball::release_velocity";
static const Vector3d DEFAULT_HOOP_CENTER(4.0, 0.0, 3.05);
static const Vector3d GRAVITY(0.0, 0.0, -9.81);
static constexpr double GRAVITY_MAGNITUDE = 9.81;
static constexpr double LOB_APEX_CLEARANCE_DEFAULT = 0.55;
static constexpr double LOB_APEX_CLEARANCE_STEP = 0.10;
static constexpr double LOB_APEX_CLEARANCE_MAX = 1.25;
static constexpr double LOB_MAX_RELEASE_SPEED = 8.0;
static constexpr double LOB_MIN_XY_DISTANCE = 1e-4;

// ─── Signal handler ──────────────────────────────────────────────────────────
bool runloop = false;
void sighandler(int) { runloop = false; }

// ─── Controller state machine ─────────────────────────────────────────────────
enum State {
    POSTURE       = 0,
    WINDUP        = 1,
    THROW         = 2,
    FOLLOW_THROUGH = 3,
    RETURN_HOME   = 4,
    HOLD_HOME     = 5
};

// ─── Release conditions ───────────────────────────────────────────────────────
// Ball must have at least this speed at release (m/s) to reach the hoop.
static constexpr double RELEASE_SPEED_MIN    = 5.5;
// Allowed launch-angle window (degrees above horizontal, in the throw plane)
static constexpr double RELEASE_ANGLE_MIN_DEG = 35.0;
static constexpr double RELEASE_ANGLE_MAX_DEG = 65.0;
// EE must be moving forward (positive X component) at release
static constexpr double RELEASE_X_VEL_MIN    = 1.0;

// ─── Helper: angle from horizontal (degrees) ─────────────────────────────────
static double launchAngleDeg(const Vector3d& v) {
    double hspeed = v.head(2).norm();   // horizontal speed (XY plane)
    return atan2(v.z(), hspeed) * 180.0 / M_PI;
}

static string stateName(int state) {
    switch (state) {
    case POSTURE: return "POSTURE";
    case WINDUP: return "WINDUP";
    case THROW: return "THROW";
    case FOLLOW_THROUGH: return "FOLLOW_THROUGH";
    case RETURN_HOME: return "RETURN_HOME";
    case HOLD_HOME: return "HOLD_HOME";
    default: return "UNKNOWN";
    }
}

static string makeLogPath(const string& stem) {
    const fs::path log_dir = fs::path(BASKETBALL_FOLDER) / "logs";
    fs::create_directories(log_dir);

    const time_t now = time(nullptr);
    tm local_tm = *localtime(&now);
    ostringstream name;
    name << stem << "_" << put_time(&local_tm, "%Y%m%d_%H%M%S") << ".csv";
    return (log_dir / name.str()).string();
}

static Vector3d safeRedisGetVec3(SaiCommon::RedisClient& redis_client,
                                 const string& key,
                                 const Vector3d& fallback) {
    try {
        const VectorXd value = redis_client.getEigen(key);
        if (value.size() == 3) {
            return value.head<3>();
        }
    } catch (const runtime_error&) {
    }
    return fallback;
}

struct LobTrajectoryPlan {
    Vector3d release_velocity = Vector3d::Zero();
    Vector3d target_position = Vector3d::Zero();
    Vector3d predicted_apex_position = Vector3d::Zero();
    Vector3d predicted_target_position = Vector3d::Zero();
    double apex_clearance = LOB_APEX_CLEARANCE_DEFAULT;
    double z_apex = 0.0;
    double horizontal_distance = 0.0;
    double t_apex = 0.0;
    double t_total = 0.0;
    double vertical_velocity_at_target = 0.0;
};

static LobTrajectoryPlan computeLobReleaseVelocity(const Vector3d& p0,
                                                   const Vector3d& pT,
                                                   const double g,
                                                   const double initial_apex_clearance,
                                                   const double max_release_speed) {
    LobTrajectoryPlan plan;
    plan.target_position = pT;

    const Vector2d dp_xy = pT.head<2>() - p0.head<2>();
    plan.horizontal_distance = dp_xy.norm();

    double apex_clearance = max(initial_apex_clearance, 0.05);
    for (int attempt = 0; attempt < 16; ++attempt) {
        const double z_reference = max(p0.z(), pT.z());
        const double z_apex = z_reference + apex_clearance;
        const double dz_up = z_apex - p0.z();
        const double dz_down = z_apex - pT.z();

        if (dz_up <= 0.0 || dz_down <= 0.0) {
            apex_clearance += LOB_APEX_CLEARANCE_STEP;
            continue;
        }

        const double v0z = sqrt(2.0 * g * dz_up);
        const double t_apex = v0z / g;
        const double t_down = sqrt(2.0 * dz_down / g);
        const double t_total = t_apex + t_down;

        Vector2d v0xy = Vector2d::Zero();
        if (plan.horizontal_distance > LOB_MIN_XY_DISTANCE) {
            v0xy = dp_xy / t_total;
        }

        Vector3d v0;
        v0 << v0xy.x(), v0xy.y(), v0z;

        const double vz_at_target = v0z - g * t_total;
        const Vector3d predicted_apex = p0 + v0 * t_apex + 0.5 * GRAVITY * t_apex * t_apex;
        const Vector3d predicted_target = p0 + v0 * t_total + 0.5 * GRAVITY * t_total * t_total;

        if (vz_at_target >= 0.0 && apex_clearance < LOB_APEX_CLEARANCE_MAX) {
            apex_clearance += LOB_APEX_CLEARANCE_STEP;
            continue;
        }

        if (v0.norm() > max_release_speed && apex_clearance < LOB_APEX_CLEARANCE_MAX) {
            apex_clearance += LOB_APEX_CLEARANCE_STEP;
            continue;
        }

        plan.release_velocity = v0;
        plan.apex_clearance = apex_clearance;
        plan.z_apex = z_apex;
        plan.t_apex = t_apex;
        plan.t_total = t_total;
        plan.vertical_velocity_at_target = vz_at_target;
        plan.predicted_apex_position = predicted_apex;
        plan.predicted_target_position = predicted_target;
        return plan;
    }

    const double z_reference = max(p0.z(), pT.z());
    plan.apex_clearance = min(max(initial_apex_clearance, 0.05), LOB_APEX_CLEARANCE_MAX);
    plan.z_apex = z_reference + plan.apex_clearance;
    const double dz_up = max(plan.z_apex - p0.z(), 1e-6);
    const double dz_down = max(plan.z_apex - pT.z(), 1e-6);
    const double v0z = sqrt(2.0 * g * dz_up);
    plan.t_apex = v0z / g;
    const double t_down = sqrt(2.0 * dz_down / g);
    plan.t_total = plan.t_apex + t_down;
    Vector2d v0xy = Vector2d::Zero();
    if (plan.horizontal_distance > LOB_MIN_XY_DISTANCE) {
        v0xy = dp_xy / plan.t_total;
    }
    plan.release_velocity << v0xy.x(), v0xy.y(), v0z;
    if (plan.release_velocity.norm() > max_release_speed) {
        plan.release_velocity *= max_release_speed / plan.release_velocity.norm();
    }
    plan.vertical_velocity_at_target = plan.release_velocity.z() - g * plan.t_total;
    plan.predicted_apex_position =
        p0 + plan.release_velocity * plan.t_apex + 0.5 * GRAVITY * plan.t_apex * plan.t_apex;
    plan.predicted_target_position =
        p0 + plan.release_velocity * plan.t_total + 0.5 * GRAVITY * plan.t_total * plan.t_total;
    return plan;
}

static Vector3d cubicHermitePosition(const Vector3d& p0,
                                     const Vector3d& v0,
                                     const Vector3d& pf,
                                     const Vector3d& vf,
                                     const double duration,
                                     const double elapsed) {
    if (duration <= 0.0) {
        return pf;
    }

    const double u = std::clamp(elapsed / duration, 0.0, 1.0);
    const double u2 = u * u;
    const double u3 = u2 * u;

    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;

    return h00 * p0 + h10 * duration * v0 + h01 * pf + h11 * duration * vf;
}

// ─────────────────────────────────────────────────────────────────────────────
int main() {
    // ── File paths ──────────────────────────────────────────────────────────
    static const string robot_file =
        string(ROBOT_FILES_FOLDER) + "/Rizon4s_gripper.urdf";

    // ── Signal handlers ─────────────────────────────────────────────────────
    signal(SIGABRT, &sighandler);
    signal(SIGTERM, &sighandler);
    signal(SIGINT,  &sighandler);

    // ── Redis ────────────────────────────────────────────────────────────────
    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect();

    // ── Robot model ──────────────────────────────────────────────────────────
    auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
    robot->setQ(redis_client.getEigen(JOINT_ANGLES_KEY));
    robot->setDq(redis_client.getEigen(JOINT_VELOCITIES_KEY));
    robot->updateModel();

    const int dof = robot->dof();
    VectorXd command_torques = VectorXd::Zero(dof);
    MatrixXd N_prec          = MatrixXd::Identity(dof, dof);

    // ── End-effector ─────────────────────────────────────────────────────────
    const string control_link  = "flange";
    const Vector3d ball_offset(0.0, 0.0, 0.13);  // ball centre in flange frame
    Affine3d compliant_frame = Affine3d::Identity();
    compliant_frame.translation() = ball_offset;

    // ── Tasks ────────────────────────────────────────────────────────────────
    auto pose_task = make_shared<SaiPrimitives::MotionForceTask>(robot, control_link, compliant_frame);
    pose_task->setPosControlGains(250, 35, 0);
    pose_task->setOriControlGains(0, 0, 0);

    auto joint_task = make_shared<SaiPrimitives::JointTask>(robot);

    // ── Joint configurations ──────────────────────────────────────────────────
    // All angles in radians.  Joint axes (from URDF):
    //   j1: Z (yaw),  j2: Y (shoulder pitch),  j3: Z (elbow yaw),
    //   j4: Y (elbow pitch), j5: Z (forearm),  j6: Y (wrist pitch), j7: Z (wrist)

    // POSTURE: neutral, arm slightly forward and elevated
    VectorXd q_posture(dof);
    q_posture << 0.0,   // j1: face forward
                -0.5,   // j2: shoulder pitched forward
                 0.0,   // j3
                 1.2,   // j4: elbow bent
                 0.0,   // j5
                 0.8,   // j6: wrist angled
                 0.0;   // j7

    // WINDUP: arm pulled back — arm rotated around base, shoulder pitched back
    VectorXd q_windup(dof);
    q_windup <<  0.0,   // j1: still facing forward
                 0.30,  // j2: shoulder pitched back (wind-up)
                 0.0,   // j3
                 1.40,  // j4: elbow bent more
                 0.0,   // j5
                -0.60,  // j6: wrist cocked back
                 0.0;   // j7

    // THROW target: arm swung forward and up — aggressive forward pitch
    VectorXd q_throw(dof);
    q_throw  <<  0.0,   // j1
                -1.20,  // j2: shoulder pitched far forward/up
                 0.0,   // j3
                -0.80,  // j4: elbow straightening
                 0.0,   // j5
                 1.80,  // j6: wrist snapping forward
                 0.0;   // j7

    // Reuse the startup ready posture as the return-home target.
    const VectorXd q_home = q_posture;

    // ── Gains ─────────────────────────────────────────────────────────────────
    auto setLowGains  = [&]() { joint_task->setGains(200, 30, 0); };
    auto setMidGains  = [&]() { joint_task->setGains(400, 40, 0); };
    auto setHighGains = [&]() { joint_task->setGains(1200, 80, 0); };  // throw
    auto setFollowGains = [&]() { joint_task->setGains(120, 18, 0); };

    // ── State machine init ────────────────────────────────────────────────────
    int   state = POSTURE;
    bool  ball_released = false;
    redis_client.set(BALL_GRIPPED_KEY,  "1");
    redis_client.set(BALL_RELEASE_KEY,  "0");
    redis_client.setEigen(RELEASE_POSITION_KEY, Vector3d(0.0, 0.0, -10.0));
    redis_client.setEigen(RELEASE_VELOCITY_KEY, Vector3d::Zero());
    redis_client.set(CONTROLLER_RUNNING_KEY, "1");
    redis_client.set(CONTROLLER_STATE_KEY,   to_string(state));

    joint_task->setGoalPosition(q_posture);
    setMidGains();

    // ── Timing ───────────────────────────────────────────────────────────────
    runloop = true;
    const double control_freq = 1000.0;   // Hz
    SaiCommon::LoopTimer timer(control_freq, 1e6);

    double state_entry_time = 0.0;  // time at which current state was entered
    double last_debug_time = -1.0;
    double last_return_debug_time = -1.0;
    double follow_start_time = -1.0;
    Vector3d follow_start_pos = Vector3d::Zero();
    Vector3d follow_start_vel = Vector3d::Zero();
    Vector3d follow_through_pos = Vector3d::Zero();
    Vector3d release_position = Vector3d::Zero();
    Vector3d release_velocity = Vector3d::Zero();
    const double follow_through_distance = 0.30;
    const double follow_through_duration = 0.60;

    cout << "Basketball throw controller started.\n";
    cout << "State: POSTURE (moving to ready position...)\n";

    ofstream log_file(makeLogPath("controller_log"));
    log_file << fixed << setprecision(6);
    log_file << "t,state,state_name,q_err_norm,dq_norm,ee_x,ee_y,ee_z,"
             << "ee_vx,ee_vy,ee_vz,ee_speed,launch_angle_deg,ball_released,"
             << "tau_0,tau_1,tau_2,tau_3,tau_4,tau_5,tau_6\n";

    while (runloop) {
        timer.waitForNextLoop();
        const double t = timer.elapsedSimTime();

        // ── Update model ────────────────────────────────────────────────────
        robot->setQ(redis_client.getEigen(JOINT_ANGLES_KEY));
        robot->setDq(redis_client.getEigen(JOINT_VELOCITIES_KEY));
        robot->updateModel();

        VectorXd q  = robot->q();
        VectorXd dq = robot->dq();

        // ── End-effector kinematics ─────────────────────────────────────────
        Vector3d ee_pos    = robot->position(control_link, ball_offset);
        MatrixXd J         = robot->J(control_link, ball_offset);      // 6×dof
        Vector3d ee_linvel = (J * dq).head(3);

        redis_client.setEigen(EE_POSITION_KEY, ee_pos);
        redis_client.setEigen(EE_VELOCITY_KEY, ee_linvel);

        // ── State machine ────────────────────────────────────────────────────
        switch (state) {

        // ──────────────────────────────────────────────────────────────────
        case POSTURE: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques() + robot->jointGravityVector();

            VectorXd err = q - q_posture;
            if (err.norm() < 0.08 && dq.norm() < 0.15) {
                state = WINDUP;
                state_entry_time = t;
                joint_task->setGoalPosition(q_windup);
                setMidGains();
                cout << "State: WINDUP (t=" << t << "s)\n";
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case WINDUP: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques() + robot->jointGravityVector();

            VectorXd err = q - q_windup;
            // Wait until settled in wind-up, then hold briefly before throw
            if (err.norm() < 0.10 && dq.norm() < 0.20) {
                double dwell = t - state_entry_time;
                if (dwell > 0.5) {   // 0.5 s pause in wind-up position
                    state = THROW;
                    state_entry_time = t;
                    joint_task->setGoalPosition(q_throw);
                    joint_task->reInitializeTask();
                    setHighGains();
                    cout << "State: THROW (t=" << t << "s)\n";
                    cout << "  Driving arm to throw target with high gains...\n";
                }
            }
            else if ((t - state_entry_time) > 1.5) {
                state = THROW;
                state_entry_time = t;
                joint_task->setGoalPosition(q_throw);
                joint_task->reInitializeTask();
                setHighGains();
                cout << "State: THROW (forced after windup timeout, t=" << t << "s)\n";
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case THROW: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques() + robot->jointGravityVector();

            // ── Check release condition ─────────────────────────────────
            if (!ball_released) {
                double speed = ee_linvel.norm();
                double angle = launchAngleDeg(ee_linvel);
                const Vector3d hoop_pos = safeRedisGetVec3(redis_client, HOOP_CENTER_KEY, DEFAULT_HOOP_CENTER);
                const Vector3d release_pos = ee_pos;
                const LobTrajectoryPlan lob_plan = computeLobReleaseVelocity(
                    release_pos,
                    hoop_pos,
                    GRAVITY_MAGNITUDE,
                    LOB_APEX_CLEARANCE_DEFAULT,
                    LOB_MAX_RELEASE_SPEED);
                const Vector3d ballistic_release_vel = lob_plan.release_velocity;
                const double ballistic_speed = ballistic_release_vel.norm();
                const double ballistic_angle = launchAngleDeg(ballistic_release_vel);
                const double predicted_impact_error =
                    (lob_plan.predicted_target_position - lob_plan.target_position).norm();

                bool speed_ok = (speed > RELEASE_SPEED_MIN);
                bool angle_ok = (angle > RELEASE_ANGLE_MIN_DEG &&
                                 angle < RELEASE_ANGLE_MAX_DEG);
                bool dir_ok   = (ee_linvel.x() > RELEASE_X_VEL_MIN);

                if (t - last_debug_time > 0.2) {
                    last_debug_time = t;
                    cout << "[THROW] speed=" << speed
                         << " angle=" << angle
                         << " vx=" << ee_linvel.x()
                         << " ee=(" << ee_pos.transpose() << ")\n";
                }

                if (speed_ok && angle_ok && dir_ok) {
                    cout << "\nCONTROLLER RELEASE TRIGGERED\n";
                    cout << "  reason           = natural release\n";
                    cout << "[LOB TRAJECTORY]\n";
                    cout << "  release position           = " << release_pos.transpose() << "\n";
                    cout << "  target position            = " << hoop_pos.transpose() << "\n";
                    cout << "  z_apex                     = " << lob_plan.z_apex << "\n";
                    cout << "  apex_clearance             = " << lob_plan.apex_clearance << "\n";
                    cout << "  horizontal distance        = " << lob_plan.horizontal_distance << "\n";
                    cout << "  release velocity           = " << ballistic_release_vel.transpose() << "\n";
                    cout << "  |v0|                       = " << ballistic_speed << "\n";
                    cout << "  t_apex                     = " << lob_plan.t_apex << "\n";
                    cout << "  t_total                    = " << lob_plan.t_total << "\n";
                    cout << "  vertical_velocity_at_target= " << lob_plan.vertical_velocity_at_target << "\n";
                    cout << "  predicted apex position    = " << lob_plan.predicted_apex_position.transpose() << "\n";
                    cout << "  predicted target position  = " << lob_plan.predicted_target_position.transpose() << "\n";
                    cout << "  target error               = " << predicted_impact_error << "\n";
                    cout << "  predicted angle            = " << ballistic_angle << " deg\n";
                    cout << "  current EE speed           = " << speed << " m/s\n";
                    cout << "  current EE angle           = " << angle << " deg\n";
                    if (lob_plan.vertical_velocity_at_target >= 0.0) {
                        cout << "  [WARNING] Ball is not descending at target.\n";
                    }

                    redis_client.setEigen(RELEASE_POSITION_KEY, release_pos);
                    redis_client.setEigen(RELEASE_VELOCITY_KEY, ballistic_release_vel);
                    redis_client.set(RELEASE_TRIGGER_KEY, "1");
                    redis_client.set(BALL_GRIPPED_KEY, "0");
                    ball_released = true;
                    release_position = release_pos;
                    release_velocity = ballistic_release_vel;
                    follow_start_time = t;
                    follow_start_pos = ee_pos;
                    follow_start_vel = ee_linvel;
                    Vector3d throw_dir = release_velocity;
                    if (throw_dir.norm() < 1e-6) {
                        throw_dir = Vector3d::UnitX();
                    } else {
                        throw_dir.normalize();
                    }
                    follow_through_pos = release_position + follow_through_distance * throw_dir;

                    pose_task->reInitializeTask();
                    pose_task->setGoalPosition(follow_start_pos);
                    joint_task->setGoalPosition(q);
                    joint_task->reInitializeTask();
                    setFollowGains();

                    cout << "  actual EE vel    = " << ee_linvel.transpose() << "\n";
                    cout << "  ball release vel = " << release_velocity.transpose() << "\n";
                    cout << "  follow target    = " << follow_through_pos.transpose() << "\n";

                    state = FOLLOW_THROUGH;
                    state_entry_time = t;
                    cout << "State: FOLLOW_THROUGH (t=" << t << "s)\n";
                }

                // Diagnostics-only timeout fallback: trigger a test launch packet
                // using the same ballistic target computed from actual release pose.
                if (!ball_released && (t - state_entry_time) > 1.5) {
                    cout << "\n[WARN] Release conditions timed out.\n";
                    cout << "  speed            = " << speed << " m/s\n";
                    cout << "  angle            = " << angle << " deg\n";
                    cout << "  vx               = " << ee_linvel.x() << " m/s\n";
                    cout << "CONTROLLER RELEASE TRIGGERED\n";
                    cout << "  reason           = timeout fallback\n";
                    cout << "[LOB TRAJECTORY]\n";
                    cout << "  release position           = " << release_pos.transpose() << "\n";
                    cout << "  target position            = " << hoop_pos.transpose() << "\n";
                    cout << "  z_apex                     = " << lob_plan.z_apex << "\n";
                    cout << "  apex_clearance             = " << lob_plan.apex_clearance << "\n";
                    cout << "  horizontal distance        = " << lob_plan.horizontal_distance << "\n";
                    cout << "  release velocity           = " << ballistic_release_vel.transpose() << "\n";
                    cout << "  |v0|                       = " << ballistic_speed << "\n";
                    cout << "  t_apex                     = " << lob_plan.t_apex << "\n";
                    cout << "  t_total                    = " << lob_plan.t_total << "\n";
                    cout << "  vertical_velocity_at_target= " << lob_plan.vertical_velocity_at_target << "\n";
                    cout << "  predicted apex position    = " << lob_plan.predicted_apex_position.transpose() << "\n";
                    cout << "  predicted target position  = " << lob_plan.predicted_target_position.transpose() << "\n";
                    cout << "  target error               = " << predicted_impact_error << "\n";
                    cout << "  predicted angle            = " << ballistic_angle << " deg\n";
                    if (lob_plan.vertical_velocity_at_target >= 0.0) {
                        cout << "  [WARNING] Ball is not descending at target.\n";
                    }

                    redis_client.setEigen(RELEASE_POSITION_KEY, release_pos);
                    redis_client.setEigen(RELEASE_VELOCITY_KEY, ballistic_release_vel);
                    redis_client.set(RELEASE_TRIGGER_KEY, "1");
                    redis_client.set(BALL_GRIPPED_KEY, "0");
                    ball_released = true;
                    release_position = release_pos;
                    release_velocity = ballistic_release_vel;
                    follow_start_time = t;
                    follow_start_pos = ee_pos;
                    follow_start_vel = ee_linvel;
                    Vector3d throw_dir = release_velocity;
                    if (throw_dir.norm() < 1e-6) {
                        throw_dir = Vector3d::UnitX();
                    } else {
                        throw_dir.normalize();
                    }
                    follow_through_pos = release_position + follow_through_distance * throw_dir;

                    pose_task->reInitializeTask();
                    pose_task->setGoalPosition(follow_start_pos);
                    joint_task->setGoalPosition(q);
                    joint_task->reInitializeTask();
                    setFollowGains();

                    cout << "  actual EE vel    = " << ee_linvel.transpose() << "\n";
                    cout << "  ball release vel = " << release_velocity.transpose() << "\n";
                    cout << "  follow target    = " << follow_through_pos.transpose() << "\n";

                    state = FOLLOW_THROUGH;
                    state_entry_time = t;
                    cout << "State: FOLLOW_THROUGH (t=" << t << "s)\n";
                }
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case FOLLOW_THROUGH: {
            const double elapsed_follow = t - follow_start_time;
            const Vector3d desired_ee_pos = cubicHermitePosition(
                follow_start_pos,
                follow_start_vel,
                follow_through_pos,
                Vector3d::Zero(),
                follow_through_duration,
                elapsed_follow);

            pose_task->setGoalPosition(desired_ee_pos);

            N_prec.setIdentity();
            pose_task->updateTaskModel(N_prec);
            joint_task->updateTaskModel(pose_task->getTaskAndPreviousNullspace());
            command_torques =
                pose_task->computeTorques() +
                joint_task->computeTorques() +
                robot->jointGravityVector();

            if (elapsed_follow >= follow_through_duration) {
                state = RETURN_HOME;
                state_entry_time = t;
                joint_task->setGoalPosition(q_home);
                joint_task->reInitializeTask();
                setMidGains();
                last_return_debug_time = -1.0;
                cout << "State: RETURN_HOME (t=" << t << "s)\n";
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case RETURN_HOME: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques() + robot->jointGravityVector();

            VectorXd err = q - q_home;
            double since = t - state_entry_time;
            if (t - last_return_debug_time > 0.5) {
                last_return_debug_time = t;
                cout << "[RETURN_HOME] q_err_norm=" << err.norm()
                     << " dq_norm=" << dq.norm() << "\n";
            }

            if (err.norm() < 0.05 && dq.norm() < 0.15) {
                state = HOLD_HOME;
                state_entry_time = t;
                joint_task->setGoalPosition(q_home);
                setMidGains();
                cout << "State: HOLD_HOME (t=" << t << "s)\n";
            } else if (since > 5.0) {
                state = HOLD_HOME;
                state_entry_time = t;
                joint_task->setGoalPosition(q_home);
                setMidGains();
                cout << "[WARN] RETURN_HOME timeout after " << since << " s\n";
                cout << "State: HOLD_HOME (t=" << t << "s)\n";
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case HOLD_HOME: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            joint_task->setGoalPosition(q_home);
            command_torques = joint_task->computeTorques() + robot->jointGravityVector();

            // Optionally print ball position every second
            static double last_print = 0.0;
            if (t - last_print > 1.0) {
                last_print = t;
                VectorXd bpos = redis_client.getEigen(BALL_POSITION_KEY);
                if (bpos.size() == 3) {
                    cout << "Ball pos: (" << bpos.transpose() << ")\n";
                }
            }
            break;
        }

        } // end switch

        const double q_err_norm = [&]() {
            if (state == POSTURE) return (q - q_posture).norm();
            if (state == WINDUP) return (q - q_windup).norm();
            if (state == THROW) return (q - q_throw).norm();
            if (state == FOLLOW_THROUGH) return (ee_pos - follow_through_pos).norm();
            if (state == RETURN_HOME || state == HOLD_HOME) return (q - q_home).norm();
            return 0.0;
        }();
        const double ee_speed = ee_linvel.norm();
        const double angle = launchAngleDeg(ee_linvel);

        log_file << t << ','
                 << state << ','
                 << stateName(state) << ','
                 << q_err_norm << ','
                 << dq.norm() << ','
                 << ee_pos.x() << ',' << ee_pos.y() << ',' << ee_pos.z() << ','
                 << ee_linvel.x() << ',' << ee_linvel.y() << ',' << ee_linvel.z() << ','
                 << ee_speed << ','
                 << angle << ','
                 << (ball_released ? 1 : 0);
        for (int i = 0; i < command_torques.size(); ++i) {
            log_file << ',' << command_torques(i);
        }
        log_file << '\n';

        // ── Publish torques & state ─────────────────────────────────────────
        redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, command_torques);
        redis_client.set(CONTROLLER_STATE_KEY, to_string(state));

    } // end while

    // ── Shutdown ─────────────────────────────────────────────────────────────
    timer.stop();
    cout << "\nController stopped.\n";
    timer.printInfoPostRun();

    redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, VectorXd::Zero(dof));
    redis_client.set(CONTROLLER_RUNNING_KEY, "0");
    log_file.close();

    return 0;
}
