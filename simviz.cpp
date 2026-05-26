/**
 * @file simviz.cpp
 * @brief Simulation and visualization for Rizon4s basketball throw.
 *
 * This program handles:
 *  1. Physics simulation via SaiSimulation (Chai3d backend)
 *  2. Visualization via SaiGraphics
 *  3. Ball GRIP logic: while gripped, ball is teleported to the end-effector
 *     each timestep so it moves with the robot arm.
 *  4. Ball RELEASE logic: on BALL_RELEASE_KEY signal, the ball's velocity is
 *     set to the end-effector velocity (Jacobian × dq) and physics takes over.
 *  5. Score detection: checks if ball passes through hoop center.
 *
 * Build: see CMakeLists.txt
 * Run:   ./simviz_basketball   (then launch controller_basketball in another terminal)
 */

#include <math.h>
#include <signal.h>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"

#include "redis_keys.h"

using namespace Eigen;
using namespace std;

// ─── Globals ──────────────────────────────────────────────────────────────────
bool fSimulationRunning = true;
void sighandler(int) { fSimulationRunning = false; }

// Mutex guards for cross-thread data
mutex mutex_torques;
mutex mutex_ball;

// Shared UI torques (from interactive mouse forces in graphics window)
VectorXd ui_torques;

// Shared ball state (updated by simulation thread, read by graphics thread)
Affine3d ball_pose    = Affine3d::Identity();
VectorXd ball_vel     = VectorXd::Zero(6);
bool     ball_gripped = true;   // starts gripped
bool     ball_scored  = false;

// ─── Names ────────────────────────────────────────────────────────────────────
static const string robot_name  = "Rizon4s";
static const string camera_name = "camera_fixed";
static const string ball_name   = "Basketball";

// ─── Hoop geometry (must match world_basketball.urdf) ─────────────────────────
static const Vector3d HOOP_CENTER(4.0, 0.0, 3.05);
static const double   HOOP_INNER_RADIUS = 0.228;   // metres
static const double   BALL_RADIUS       = 0.12;    // metres
// "through the hoop" if ball centre is within scoring_radius of hoop centre
// while passing through the hoop plane (z ≈ 3.05 descending)
static const double SCORE_RADIUS = HOOP_INNER_RADIUS - BALL_RADIUS;  // 0.108m

// Offset from flange to ball centre when gripped (in flange local frame)
static const Vector3d BALL_IN_FLANGE(0.0, 0.0, 0.13);

// ─── Forward declaration ──────────────────────────────────────────────────────
void simulation(shared_ptr<SaiSimulation::SaiSimulation> sim,
                shared_ptr<SaiModel::SaiModel>           robot);

// ─────────────────────────────────────────────────────────────────────────────
int main() {
    // ── File paths ──────────────────────────────────────────────────────────
    static const string robot_file =
        string(ROBOT_FILES_FOLDER) + "/Rizon4s_gripper.urdf";
    static const string world_file =
        string(WORLD_FILES_FOLDER) + "/world_basketball.urdf";

    cout << "Basketball Throw Simulation\n";
    cout << "  World : " << world_file  << "\n";
    cout << "  Robot : " << robot_file  << "\n";
    cout << "  Hoop  : (" << HOOP_CENTER.transpose() << ")  r=" << HOOP_INNER_RADIUS << "m\n\n";

    // ── Signal handler ──────────────────────────────────────────────────────
    signal(SIGABRT, &sighandler);
    signal(SIGTERM, &sighandler);
    signal(SIGINT,  &sighandler);

    // ── Redis ───────────────────────────────────────────────────────────────
    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect();

    // ── Robot model (for kinematics: Jacobian, FK) ──────────────────────────
    auto robot = make_shared<SaiModel::SaiModel>(robot_file, false);
    robot->updateModel();
    int dof = robot->dof();
    ui_torques = VectorXd::Zero(dof);

    // ── Graphics ────────────────────────────────────────────────────────────
    auto graphics = make_shared<SaiGraphics::SaiGraphics>(
        world_file, camera_name, false);
    graphics->setBackgroundColor(0.25, 0.50, 0.80);   // basketball-arena blue
    graphics->addUIForceInteraction(robot_name);

    // ── Simulation ──────────────────────────────────────────────────────────
    auto sim = make_shared<SaiSimulation::SaiSimulation>(world_file, false);

    // Set initial joint positions (arm in "ready" posture — matches controller POSTURE)
    // q_posture = [0, -0.5, 0, 1.2, 0, 0.8, 0] rad
    VectorXd q_init = VectorXd::Zero(dof);
    q_init << 0.0, -0.5, 0.0, 1.2, 0.0, 0.8, 0.0;
    sim->setJointPositions(robot_name, q_init);
    sim->setJointVelocities(robot_name, VectorXd::Zero(dof));

    // Physics parameters
    sim->setCollisionRestitution(0.75);   // basketball bounces
    sim->setCoeffFrictionStatic(0.6);
    sim->setCoeffFrictionDynamic(0.4);

    // Get initial ball pose from simulation
    ball_pose = sim->getObjectPose(ball_name);
    ball_vel  = sim->getObjectVelocity(ball_name);

    // ── Init Redis state ────────────────────────────────────────────────────
    redis_client.setEigen(JOINT_ANGLES_KEY,           q_init);
    redis_client.setEigen(JOINT_VELOCITIES_KEY,       VectorXd::Zero(dof));
    redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, VectorXd::Zero(dof));
    redis_client.set(BALL_GRIPPED_KEY, "1");
    redis_client.set(BALL_RELEASE_KEY, "0");
    redis_client.set(CONTROLLER_RUNNING_KEY, "0");
    redis_client.set(SCORE_KEY, "0");

    // Publish hoop centre for controller to use in trajectory planning
    redis_client.setEigen(HOOP_CENTER_KEY, HOOP_CENTER);

    // ── Launch simulation thread ────────────────────────────────────────────
    thread sim_thread(simulation, sim, robot);

    // ── Graphics loop (main thread) ─────────────────────────────────────────
    cout << "Visualisation window open. Launch controller_basketball in another terminal.\n";
    while (graphics->isWindowOpen() && fSimulationRunning) {
        // Update robot visual
        graphics->updateRobotGraphics(robot_name,
            redis_client.getEigen(JOINT_ANGLES_KEY));

        // Update ball visual
        {
            lock_guard<mutex> lock(mutex_ball);
            graphics->updateObjectGraphics(ball_name, ball_pose);
        }

        graphics->renderGraphicsWorld();

        // Collect interactive mouse torques for safety / demonstration
        {
            lock_guard<mutex> lock(mutex_torques);
            ui_torques = graphics->getUITorques(robot_name);
        }
    }

    fSimulationRunning = false;
    sim_thread.join();

    // Zero torques on exit
    redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, VectorXd::Zero(dof));
    redis_client.set(CONTROLLER_RUNNING_KEY, "0");

    return 0;
}

// ─────────────────────────────────────────────────────────────────────────────
void simulation(shared_ptr<SaiSimulation::SaiSimulation> sim,
                shared_ptr<SaiModel::SaiModel>           robot)
{
    auto redis_client = SaiCommon::RedisClient();
    redis_client.connect();

    const int    dof      = robot->dof();
    const double sim_freq = 2000.0;           // Hz
    const double dt       = 1.0 / sim_freq;

    sim->setTimestep(dt);
    sim->enableGravityCompensation(false);    // controller provides full torques
    sim->enableJointLimits(robot_name);

    SaiCommon::LoopTimer timer(sim_freq);

    // Score-detection state
    double ball_z_prev      = HOOP_CENTER.z() + 1.0;  // last frame z (above hoop)
    int    score_count      = 0;
    double score_cooldown   = 0.0;                     // seconds since last score

    VectorXd q(dof), dq(dof);

    while (fSimulationRunning) {
        timer.waitForNextLoop();
        const double elapsed = timer.elapsedSimTime();

        // ── Read commanded torques ─────────────────────────────────────────
        VectorXd cmd_torques = redis_client.getEigen(JOINT_TORQUES_COMMANDED_KEY);
        {
            lock_guard<mutex> lock(mutex_torques);
            sim->setJointTorques(robot_name, cmd_torques + ui_torques);
        }

        // ── Step physics ───────────────────────────────────────────────────
        sim->integrate();

        // ── Read new robot state ───────────────────────────────────────────
        q  = sim->getJointPositions(robot_name);
        dq = sim->getJointVelocities(robot_name);

        // ── Publish robot state to Redis ───────────────────────────────────
        redis_client.setEigen(JOINT_ANGLES_KEY,     q);
        redis_client.setEigen(JOINT_VELOCITIES_KEY, dq);

        // ── Update robot model for kinematics ─────────────────────────────
        robot->setQ(q);
        robot->setDq(dq);
        robot->updateModel();

        // ── End-effector kinematics ────────────────────────────────────────
        // position() and J() use the flange link + local offset to ball centre
        Vector3d ee_pos = robot->position("flange", BALL_IN_FLANGE);
        Matrix3d ee_rot = robot->rotation("flange");
        MatrixXd J      = robot->J("flange", BALL_IN_FLANGE);  // 6×dof
        Vector3d ee_lin_vel = (J * dq).head(3);
        Vector3d ee_ang_vel = (J * dq).tail(3);

        redis_client.setEigen(EE_POSITION_KEY, ee_pos);
        redis_client.setEigen(EE_VELOCITY_KEY, ee_lin_vel);

        // ── Ball grip / release logic ──────────────────────────────────────
        bool gripped = (redis_client.get(BALL_GRIPPED_KEY) == "1");
        bool do_release = (redis_client.get(BALL_RELEASE_KEY) == "1");

        if (gripped) {
            // ── GRIPPED: teleport ball to end-effector each step ────────────
            // Build pose: position = EE world pos, orientation = EE orientation
            Affine3d desired_pose = Affine3d::Identity();
            desired_pose.translation() = ee_pos;
            desired_pose.linear()      = ee_rot;

            // Override ball position in simulation
            // Note: SaiSimulation exposes setObjectPose() for dynamic objects.
            // If your version uses a different API, check SaiSimulation.h.
            sim->setObjectPose(ball_name, desired_pose);

            // Zero velocity so ball tracks EE smoothly (velocity set below at release)
            VectorXd zero_vel = VectorXd::Zero(6);
            sim->setObjectVelocity(ball_name, zero_vel);

            if (do_release) {
                // ── RELEASE: apply EE velocity to ball and let physics run ──
                cout << "\n[simviz] BALL RELEASED!\n";
                cout << "  EE position  : " << ee_pos.transpose() << "\n";
                cout << "  EE velocity  : " << ee_lin_vel.transpose() << "\n";
                cout << "  Speed        : " << ee_lin_vel.norm() << " m/s\n";

                // Compute release angle from horizontal (XZ plane)
                double speed = ee_lin_vel.norm();
                if (speed > 0.01) {
                    double angle_deg = atan2(ee_lin_vel.z(),
                                            ee_lin_vel.head(2).norm()) * 180.0 / M_PI;
                    cout << "  Launch angle : " << angle_deg << "°\n";
                }

                // Set ball velocity to current EE velocity
                // SaiSimulation velocity convention: [omega_x, omega_y, omega_z, vx, vy, vz]
                // (check your SaiSimulation.h — may be [v, omega] in some versions)
                VectorXd release_vel(6);
                release_vel << ee_ang_vel, ee_lin_vel;  // [omega; v] convention
                sim->setObjectVelocity(ball_name, release_vel);

                // Update grip flags
                redis_client.set(BALL_GRIPPED_KEY, "0");
                redis_client.set(BALL_RELEASE_KEY, "0");
                ball_gripped = false;

                // Re-enable gravity on the ball (if disabled)
                // sim->setObjectGravity(ball_name, true);  // uncomment if needed
            }
        }
        // else: ball is free — physics handles everything.

        // ── Read ball pose & velocity from simulation ──────────────────────
        Affine3d  bp  = sim->getObjectPose(ball_name);
        VectorXd  bv  = sim->getObjectVelocity(ball_name);

        {
            lock_guard<mutex> lock(mutex_ball);
            ball_pose = bp;
            ball_vel  = bv;
        }

        redis_client.setEigen(BALL_POSITION_KEY, bp.translation());

        // ── Score detection ────────────────────────────────────────────────
        // Ball "scores" when its centre passes through the hoop plane (z=3.05)
        // moving downward, within SCORE_RADIUS of hoop centre.
        if (!gripped) {
            score_cooldown = max(0.0, score_cooldown - dt);

            Vector3d bpos = bp.translation();
            double bz     = bpos.z();

            // Detect downward crossing of hoop plane
            if (ball_z_prev > HOOP_CENTER.z() && bz <= HOOP_CENTER.z()
                && score_cooldown <= 0.0)
            {
                // Horizontal distance from hoop centre at crossing
                Vector2d horiz_err(bpos.x() - HOOP_CENTER.x(),
                                   bpos.y() - HOOP_CENTER.y());
                double dist = horiz_err.norm();

                if (dist < SCORE_RADIUS) {
                    score_count++;
                    score_cooldown = 2.0;   // 2-second cooldown to avoid double-count
                    cout << "\n*** SCORE! Ball through the hoop! ***\n";
                    cout << "  Ball centre offset from hoop: " << dist*100.0 << " cm\n";
                    cout << "  Total score: " << score_count * 2 << " pts\n\n";
                    redis_client.set(SCORE_KEY, to_string(score_count));
                }
            }
            ball_z_prev = bz;
        } else {
            ball_z_prev = HOOP_CENTER.z() + 1.0;  // reset while gripped
        }
    }

    timer.stop();
    cout << "\n[simviz] Simulation ended.\n";
    timer.printInfoPostRun();
}
