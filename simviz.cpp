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
 * Run:   ~/cs225_wd/cs225a/bin/basket/simviz_basket
 *        (then launch ~/cs225_wd/cs225a/bin/basket/controller_basket
 *        in another terminal)
 */

#include <math.h>
#include <signal.h>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <ctime>

#include "SaiGraphics.h"
#include "SaiModel.h"
#include "SaiSimulation.h"
#include "redis/RedisClient.h"
#include "timer/LoopTimer.h"

#include "redis_keys.h"

using namespace Eigen;
using namespace std;
namespace fs = std::filesystem;

static const string RELEASE_TRIGGER_KEY  = BALL_RELEASE_KEY;
static const string RELEASE_POSITION_KEY = "sai::sim::basketball::release_position";
static const string RELEASE_VELOCITY_KEY = "sai::sim::basketball::release_velocity";
static const Vector3d PARKED_BALL_POSITION(0.0, 0.0, -10.0);
static const Vector3d GRAVITY(0.0, 0.0, -9.81);

static string safeRedisGet(SaiCommon::RedisClient& redis_client,
                           const string& key,
                           const string& fallback) {
    try {
        return redis_client.get(key);
    } catch (const runtime_error&) {
        return fallback;
    }
}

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

static string makeLogPath(const string& stem) {
    const fs::path log_dir = fs::path(BASKETBALL_FOLDER) / "logs";
    fs::create_directories(log_dir);

    const time_t now = time(nullptr);
    tm local_tm = *localtime(&now);
    ostringstream name;
    name << stem << "_" << put_time(&local_tm, "%Y%m%d_%H%M%S") << ".csv";
    return (log_dir / name.str()).string();
}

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

    // Park ball offscreen until explicit release.
    Affine3d parked_ball_pose = Affine3d::Identity();
    parked_ball_pose.translation() = PARKED_BALL_POSITION;
    sim->setObjectPose(ball_name, parked_ball_pose);
    sim->setObjectVelocity(ball_name, Vector3d::Zero(), Vector3d::Zero());
    ball_pose = parked_ball_pose;
    ball_vel  = VectorXd::Zero(6);

    // ── Init Redis state ────────────────────────────────────────────────────
    redis_client.setEigen(JOINT_ANGLES_KEY,           q_init);
    redis_client.setEigen(JOINT_VELOCITIES_KEY,       VectorXd::Zero(dof));
    redis_client.setEigen(JOINT_TORQUES_COMMANDED_KEY, VectorXd::Zero(dof));
    redis_client.set(BALL_GRIPPED_KEY, "1");
    redis_client.set(RELEASE_TRIGGER_KEY, "0");
    redis_client.setEigen(RELEASE_POSITION_KEY, PARKED_BALL_POSITION);
    redis_client.setEigen(RELEASE_VELOCITY_KEY, Vector3d::Zero());
    redis_client.set(CONTROLLER_RUNNING_KEY, "0");
    redis_client.set(SCORE_KEY, "0");

    // Publish hoop centre for controller to use in trajectory planning
    redis_client.setEigen(HOOP_CENTER_KEY, HOOP_CENTER);

    // ── Launch simulation thread ────────────────────────────────────────────
    thread sim_thread(simulation, sim, robot);

    // ── Graphics loop (main thread) ─────────────────────────────────────────
    cout << "Visualisation window open. Launch controller_basket in another terminal.\n";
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
    bool   ball_released    = false;

    VectorXd q(dof), dq(dof);
    VectorXd q_home = VectorXd::Zero(dof);
    q_home << 0.0, -0.5, 0.0, 1.2, 0.0, 0.8, 0.0;

    ofstream log_file(makeLogPath("simviz_log"));
    log_file << fixed << setprecision(6);
    log_file << "t,controller_running,controller_state,ball_gripped,ball_release_cmd,"
             << "q0,q1,q2,q3,q4,q5,q6,dq0,dq1,dq2,dq3,dq4,dq5,dq6,"
             << "ee_x,ee_y,ee_z,ee_vx,ee_vy,ee_vz,"
             << "ball_x,ball_y,ball_z,ball_vx,ball_vy,ball_vz,score\n";

    const fs::path trajectory_path = fs::path(BASKETBALL_FOLDER) / "logs" / "ball_trajectory_actual.csv";
    ofstream trajectory_log(trajectory_path.string(), ios::out | ios::trunc);
    trajectory_log << fixed << setprecision(6);
    trajectory_log << "sim_t,time_since_release,"
                   << "release_x,release_y,release_z,"
                   << "release_vx,release_vy,release_vz,"
                   << "pred_x,pred_y,pred_z,"
                   << "ball_x,ball_y,ball_z,"
                   << "ball_vx,ball_vy,ball_vz,"
                   << "hoop_x,hoop_y,hoop_z,"
                   << "miss_to_predicted,miss_to_hoop\n";

    double release_time = -1.0;
    Vector3d release_position = Vector3d::Zero();
    Vector3d release_velocity = Vector3d::Zero();

    while (fSimulationRunning) {
        timer.waitForNextLoop();
        const double elapsed = timer.elapsedSimTime();

        // ── Read commanded torques ─────────────────────────────────────────
        VectorXd cmd_torques = redis_client.getEigen(JOINT_TORQUES_COMMANDED_KEY);

        q  = sim->getJointPositions(robot_name);
        dq = sim->getJointVelocities(robot_name);
        robot->setQ(q);
        robot->setDq(dq);
        robot->updateModel();

        // Before the controller starts, keep the robot near its initial ready
        // posture so it does not sag into the joint limits under gravity.
        if (safeRedisGet(redis_client, CONTROLLER_RUNNING_KEY, "0") != "1") {
            const VectorXd q_err = q_home - q;
            cmd_torques = robot->jointGravityVector() + 50.0 * q_err - 12.0 * dq;
        }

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
        MatrixXd J      = robot->J("flange", BALL_IN_FLANGE);  // 6×dof
        Vector3d ee_lin_vel = (J * dq).head(3);

        redis_client.setEigen(EE_POSITION_KEY, ee_pos);
        redis_client.setEigen(EE_VELOCITY_KEY, ee_lin_vel);

        // ── Ball release plumbing ──────────────────────────────────────────
        const bool do_release = (safeRedisGet(redis_client, RELEASE_TRIGGER_KEY, "0") == "1");
        if (!ball_released) {
            Affine3d desired_pose = Affine3d::Identity();
            desired_pose.translation() = PARKED_BALL_POSITION;
            sim->setObjectPose(ball_name, desired_pose);
            sim->setObjectVelocity(ball_name, Vector3d::Zero(), Vector3d::Zero());
        }

        if (do_release && !ball_released) {
            const Vector3d release_pos = redis_client.getEigen(RELEASE_POSITION_KEY);
            const Vector3d release_vel = redis_client.getEigen(RELEASE_VELOCITY_KEY);
            const Affine3d pre_release_pose = sim->getObjectPose(ball_name);

            cout << "\n[simviz] Release trigger received\n";
            cout << "  Ball pose before release : " << pre_release_pose.translation().transpose() << "\n";
            cout << "  release pos from Redis   : " << release_pos.transpose() << "\n";
            cout << "  release vel from Redis   : " << release_vel.transpose() << "\n";

            Affine3d release_pose = Affine3d::Identity();
            release_pose.translation() = release_pos;
            sim->setObjectPose(ball_name, release_pose);
            sim->setObjectVelocity(ball_name, release_vel, Vector3d::Zero());

            const Affine3d applied_pose = sim->getObjectPose(ball_name);
            const VectorXd applied_twist = sim->getObjectVelocity(ball_name);
            cout << "SIMVIZ BALL RELEASE APPLIED\n";
            cout << "  Ball pose after release  : " << applied_pose.translation().transpose() << "\n";
            cout << "  Ball velocity applied    : " << release_vel.transpose() << "\n";
            cout << "  Ball twist after set     : " << applied_twist.transpose() << "\n";
            if (applied_twist.size() >= 3) {
                cout << "  Ball linear vel head(3)  : " << applied_twist.head(3).transpose() << "\n";
            }

            release_time = elapsed;
            release_position = release_pos;
            release_velocity = release_vel;

            ball_released = true;
            ball_gripped = false;
            redis_client.set(BALL_GRIPPED_KEY, "0");
            redis_client.set(RELEASE_TRIGGER_KEY, "0");
        }

        // ── Read ball pose & velocity from simulation ──────────────────────
        Affine3d  bp  = sim->getObjectPose(ball_name);
        VectorXd  bv  = sim->getObjectVelocity(ball_name);

        {
            lock_guard<mutex> lock(mutex_ball);
            ball_pose = bp;
            ball_vel  = bv;
        }

        Vector3d ball_linear_velocity = Vector3d::Zero();
        if (bv.size() >= 3) {
            ball_linear_velocity = bv.head(3);
        }

        redis_client.setEigen(BALL_POSITION_KEY, bp.translation());
        redis_client.setEigen(BALL_VELOCITY_KEY, ball_linear_velocity);

        if (ball_released && release_time >= 0.0) {
            const double time_since_release = elapsed - release_time;
            if (time_since_release <= 2.0) {
                const Vector3d predicted_ball_pos =
                    release_position + release_velocity * time_since_release +
                    0.5 * GRAVITY * time_since_release * time_since_release;
                const Vector3d actual_ball_pos = bp.translation();
                trajectory_log << elapsed << ','
                               << time_since_release << ','
                               << release_position.x() << ',' << release_position.y() << ',' << release_position.z() << ','
                               << release_velocity.x() << ',' << release_velocity.y() << ',' << release_velocity.z() << ','
                               << predicted_ball_pos.x() << ',' << predicted_ball_pos.y() << ',' << predicted_ball_pos.z() << ','
                               << actual_ball_pos.x() << ',' << actual_ball_pos.y() << ',' << actual_ball_pos.z() << ','
                               << ball_linear_velocity.x() << ',' << ball_linear_velocity.y() << ',' << ball_linear_velocity.z() << ','
                               << HOOP_CENTER.x() << ',' << HOOP_CENTER.y() << ',' << HOOP_CENTER.z() << ','
                               << (actual_ball_pos - predicted_ball_pos).norm() << ','
                               << (actual_ball_pos - HOOP_CENTER).norm() << '\n';
            }
        }

        // ── Score detection ────────────────────────────────────────────────
        // Ball "scores" when its centre passes through the hoop plane (z=3.05)
        // moving downward, within SCORE_RADIUS of hoop centre.
        if (ball_released) {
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

        const string controller_running = safeRedisGet(redis_client, CONTROLLER_RUNNING_KEY, "0");
        const string controller_state = safeRedisGet(redis_client, CONTROLLER_STATE_KEY, "-1");

        log_file << elapsed << ','
                 << (controller_running == "1" ? 1 : 0) << ','
                 << controller_state << ','
                 << (ball_released ? 0 : 1) << ','
                 << (do_release ? 1 : 0);
        for (int i = 0; i < q.size(); ++i) {
            log_file << ',' << q(i);
        }
        for (int i = 0; i < dq.size(); ++i) {
            log_file << ',' << dq(i);
        }
        log_file << ','
                 << ee_pos.x() << ',' << ee_pos.y() << ',' << ee_pos.z() << ','
                 << ee_lin_vel.x() << ',' << ee_lin_vel.y() << ',' << ee_lin_vel.z() << ','
                 << bp.translation().x() << ',' << bp.translation().y() << ',' << bp.translation().z() << ','
                 << ball_linear_velocity.x() << ',' << ball_linear_velocity.y() << ',' << ball_linear_velocity.z() << ','
                 << score_count << '\n';
    }

    timer.stop();
    cout << "\n[simviz] Simulation ended.\n";
    timer.printInfoPostRun();
    log_file.close();
    trajectory_log.close();
}
