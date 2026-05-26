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
#include <iostream>
#include <string>

#include "SaiModel.h"
#include "SaiPrimitives.h"
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"

#include "redis_keys.h"

using namespace std;
using namespace Eigen;
using namespace SaiPrimitives;

// ─── Signal handler ──────────────────────────────────────────────────────────
bool runloop = false;
void sighandler(int) { runloop = false; }

// ─── Controller state machine ─────────────────────────────────────────────────
enum State {
    POSTURE       = 0,
    WINDUP        = 1,
    THROW         = 2,
    FOLLOWTHROUGH = 3,
    DONE          = 4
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

    // ── Joint task ───────────────────────────────────────────────────────────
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

    // FOLLOWTHROUGH: continue past throw into natural decel
    VectorXd q_followthrough(dof);
    q_followthrough << 0.0, -1.40, 0.0, -1.00, 0.0, 2.00, 0.0;

    // ── Gains ─────────────────────────────────────────────────────────────────
    auto setLowGains  = [&]() { joint_task->setGains(200, 30, 0); };
    auto setMidGains  = [&]() { joint_task->setGains(400, 40, 0); };
    auto setHighGains = [&]() { joint_task->setGains(1200, 80, 0); };  // throw

    // ── State machine init ────────────────────────────────────────────────────
    int   state = POSTURE;
    bool  ball_released = false;

    redis_client.set(BALL_GRIPPED_KEY,  "1");
    redis_client.set(BALL_RELEASE_KEY,  "0");
    redis_client.set(CONTROLLER_RUNNING_KEY, "1");
    redis_client.set(CONTROLLER_STATE_KEY,   to_string(state));

    joint_task->setGoalPosition(q_posture);
    setMidGains();

    // ── Timing ───────────────────────────────────────────────────────────────
    runloop = true;
    const double control_freq = 1000.0;   // Hz
    SaiCommon::LoopTimer timer(control_freq, 1e6);

    double state_entry_time = 0.0;  // time at which current state was entered

    cout << "Basketball throw controller started.\n";
    cout << "State: POSTURE (moving to ready position...)\n";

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
            command_torques = joint_task->computeTorques();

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
            command_torques = joint_task->computeTorques();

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
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case THROW: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques();

            // ── Check release condition ─────────────────────────────────
            if (!ball_released) {
                double speed = ee_linvel.norm();
                double angle = launchAngleDeg(ee_linvel);

                bool speed_ok = (speed > RELEASE_SPEED_MIN);
                bool angle_ok = (angle > RELEASE_ANGLE_MIN_DEG &&
                                 angle < RELEASE_ANGLE_MAX_DEG);
                bool dir_ok   = (ee_linvel.x() > RELEASE_X_VEL_MIN);

                if (speed_ok && angle_ok && dir_ok) {
                    cout << "\nRelease conditions met!\n";
                    cout << "  Speed : " << speed << " m/s\n";
                    cout << "  Angle : " << angle << "°\n";
                    cout << "  EE pos: " << ee_pos.transpose() << "\n";

                    // Signal simviz to release the ball
                    redis_client.set(BALL_RELEASE_KEY, "1");
                    redis_client.set(BALL_GRIPPED_KEY, "0");
                    ball_released = true;

                    // Transition to follow-through
                    state = FOLLOWTHROUGH;
                    state_entry_time = t;
                    joint_task->setGoalPosition(q_followthrough);
                    setMidGains();
                    cout << "State: FOLLOWTHROUGH (t=" << t << "s)\n";
                }

                // Safety: if arm reached throw target but conditions not met,
                // release anyway after 0.5 s to avoid stalling
                if (!ball_released && (t - state_entry_time) > 1.5) {
                    cout << "\n[WARN] Release timeout — forcing release.\n";
                    cout << "  Speed was: " << speed << " m/s  angle: " << angle << "°\n";
                    redis_client.set(BALL_RELEASE_KEY, "1");
                    redis_client.set(BALL_GRIPPED_KEY, "0");
                    ball_released = true;

                    state = FOLLOWTHROUGH;
                    state_entry_time = t;
                    joint_task->setGoalPosition(q_followthrough);
                    setMidGains();
                }
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case FOLLOWTHROUGH: {
            N_prec.setIdentity();
            joint_task->updateTaskModel(N_prec);
            command_torques = joint_task->computeTorques();

            VectorXd err = q - q_followthrough;
            double since = t - state_entry_time;
            if ((err.norm() < 0.15 && dq.norm() < 0.10) || since > 3.0) {
                state = DONE;
                state_entry_time = t;
                cout << "State: DONE (t=" << t << "s)\n";
                cout << "  Watch the ball fly!\n";
            }
            break;
        }

        // ──────────────────────────────────────────────────────────────────
        case DONE: {
            // Gravity compensation only — arm holds final position
            command_torques = robot->jointGravityVector();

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

    return 0;
}
