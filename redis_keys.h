/**
 * @file redis_keys.h
 * @brief Shared Redis key definitions for basketball throw simulation.
 *
 * Communication flow:
 *   simviz  →  controller : JOINT_ANGLES_KEY, JOINT_VELOCITIES_KEY
 *   controller → simviz   : JOINT_TORQUES_COMMANDED_KEY
 *   controller → simviz   : BALL_RELEASE_KEY (triggers ball release)
 *   simviz   → controller  : BALL_POSITION_KEY, BALL_VELOCITY_KEY
 */

#pragma once

// ─── Robot State (simviz → controller) ───────────────────────────────────────
const std::string JOINT_ANGLES_KEY          = "sai::sim::rizon4s::sensors::q";
const std::string JOINT_VELOCITIES_KEY      = "sai::sim::rizon4s::sensors::dq";

// ─── Control Command (controller → simviz) ───────────────────────────────────
const std::string JOINT_TORQUES_COMMANDED_KEY = "sai::sim::rizon4s::actuators::fgc";

// ─── Controller Lifecycle ─────────────────────────────────────────────────────
const std::string CONTROLLER_RUNNING_KEY    = "sai::sim::rizon4s::controller::running";

// ─── Ball Grip / Release (controller → simviz) ───────────────────────────────
// "1" = ball is gripped (simviz keeps ball at EE)
// "0" = ball is released (physics takes over)
const std::string BALL_GRIPPED_KEY         = "sai::sim::basketball::gripped";

// Set to "1" by controller when it wants to release the ball.
// simviz reads this, sets ball velocity = EE velocity, clears BALL_GRIPPED_KEY.
const std::string BALL_RELEASE_KEY         = "sai::sim::basketball::release";

// ─── Ball State (simviz → controller, for monitoring) ────────────────────────
const std::string BALL_POSITION_KEY        = "sai::sim::basketball::position";
const std::string BALL_VELOCITY_KEY        = "sai::sim::basketball::velocity";

// ─── Controller State (controller → simviz, for display/logging) ─────────────
// 0=POSTURE, 1=WINDUP, 2=THROW, 3=FOLLOWTHROUGH, 4=DONE
const std::string CONTROLLER_STATE_KEY     = "sai::sim::rizon4s::controller::state";

// ─── End-effector state (controller → simviz, for ball tracking) ─────────────
const std::string EE_POSITION_KEY          = "sai::sim::rizon4s::ee::position";
const std::string EE_VELOCITY_KEY          = "sai::sim::rizon4s::ee::velocity";

// ─── Score tracking (simviz → display) ───────────────────────────────────────
const std::string SCORE_KEY                = "sai::sim::basketball::score";
const std::string HOOP_CENTER_KEY          = "sai::sim::basketball::hoop_center";
