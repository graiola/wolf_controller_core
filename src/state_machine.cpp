/**
 * @file state_machine.cpp
 * @author Gennaro Raiola
 * @date 1 November, 2021
 * @brief This file contains the StateMachine code
 */

#include <cmath>

#include <wolf_controller_core/state_machine.h>
#include <wolf_controller_core/controller_core.h>
#include <wolf_controller_core/posture_transition.h>
#include <wolf_controller_utils/geometry.h>
using namespace wolf_wbid;
using namespace wolf_controller;
using namespace wolf_controller_utils;

namespace {
constexpr double posture_transition_seconds = 5.0;
// The quintic's peak speed is 1.875 times its mean. Double the arm ramp
// duration so its peak stays below the existing linear ramp's speed.
constexpr double arm_posture_transition_seconds = 2.0 * posture_transition_seconds;
constexpr double initialization_seconds = 10.0;
constexpr double arm_settling_seconds = 0.5;
constexpr double stand_up_loading_timeout = 0.75;
constexpr double stand_up_loading_distance = 0.025;
constexpr double stand_up_loading_seconds = 0.30;
constexpr double stand_down_support_confirmation = 0.06;
constexpr double stand_down_support_wait_limit = 1.0;
constexpr double coupled_stop_support_wait_limit = 2.0;
constexpr double coupled_missing_support_limit = 0.08;
constexpr double coupled_foothold_height_tolerance = 0.025;
constexpr double park_missing_support_limit = 0.08;
}

std::string enumToString(StateMachine::states_t state) {
  switch (state) {
  case StateMachine::IDLE:          return "IDLE";
  case StateMachine::INIT:          return "INIT";
  case StateMachine::STANDING_UP:   return "STANDING_UP";
  case StateMachine::ACTIVE:        return "ACTIVE";
  case StateMachine::PARKED:        return "PARKED";
  case StateMachine::STANDING_DOWN: return "STANDING_DOWN";
  case StateMachine::ANOMALY:       return "ANOMALY";
  default:                          return "UNKNOWN";
  }
}

//////////////////////////////////////////////////////////////////////////////
// State Machine Implementation
StateMachine::StateMachine(ControllerCore* controller)
  : state_changed_(true), controller_(controller), current_state_(IDLE), previous_state_(N_STATES), current_state_str_("IDLE") {
  states_[IDLE] = std::make_shared<ControllerIdleState>();
  states_[INIT] = std::make_shared<ControllerInitState>();
  states_[STANDING_UP] = std::make_shared<ControllerStandingUpState>();
  states_[ACTIVE] = std::make_shared<ControllerActiveState>();
  states_[STANDING_DOWN] = std::make_shared<ControllerStandingDownState>();
  states_[ANOMALY] = std::make_shared<ControllerAnomalyState>();
  states_[PARKED] = std::make_shared<ControllerParkedState>();

}

void StateMachine::updateStateMachine(const double& dt)
{
  if(state_changed_)
  {
    // NOTE: this is executing onExit and onEntry and Update on one tick
    if(state_changed_ && states_.find(previous_state_) != states_.end())
      states_[previous_state_]->onExit(this);

    if(state_changed_ && states_.find(current_state_) != states_.end())
      states_[current_state_]->onEntry(this);

    state_changed_ = false;
  }

  if (states_.find(current_state_) != states_.end())
    states_[current_state_]->updateStateMachine(this, dt);

  // save the state as string
  current_state_str_ = enumToString(current_state_);
}

void StateMachine::setCurrentState(StateMachine::states_t new_state)
{
  const auto current = current_state_.load();
  // Reasserting a visible state must retain any pending exit/entry callbacks.
  if (new_state == current) return;
  PRINT_INFO_NAMED(CLASS_NAME,"Change state to "<<enumToString(new_state));
  previous_state_.store(current);
  current_state_ = new_state;
  state_changed_ = true;
}

std::string StateMachine::getStateAsString()
{
  return enumToString(current_state_);
}

std::vector<std::string> StateMachine::getStatesAsString()
{
  std::vector<std::string> states;
  for(unsigned int i=0; i< N_STATES; i++)
    states.push_back(enumToString(static_cast<states_t>(i)));

  return states;
}

StateMachine::states_t StateMachine::getCurrentState()
{
  return current_state_;
}

StateMachine::states_t StateMachine::getPreviousState()
{
  return previous_state_;
}

ControllerCore *StateMachine::getController()
{
  return controller_;
}

/////////////////////////////////// IDLE ///////////////////////////////////////////
void ControllerIdleState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  if (controller->robot_model_->getNumberArms() > 0) {
    if (!controller->armJointsClearOfStops()) {
      controller->posture_ = ControllerCore::posture_t::DOWN;
      settled_duration_ = 0.0;
      return;
    }
    const bool settled = controller->id_prob_->armJointSpeedsSettled(controller->joint_velocities_) &&
                         !controller->robot_model_->isRobotFalling(dt);
    settled_duration_ = settled ? std::min(arm_settling_seconds, settled_duration_ + dt) : 0.0;
    if (settled_duration_ < arm_settling_seconds) return;
  }
  if (controller->posture_ == ControllerCore::posture_t::UP)
    state_machine->setCurrentState(StateMachine::INIT);
}

void ControllerIdleState::onEntry(StateMachine *state_machine)
{
  settled_duration_ = 0.0;
  state_machine->getController()->id_prob_->reportSolveTiming();
}

void ControllerIdleState::onExit(StateMachine* state_machine) {
  ControllerCore* controller = state_machine->getController();
  controller->reset();
}

/////////////////////////////////// INIT ///////////////////////////////////////////
ControllerInitState::ControllerInitState()
{
  ramp_ = std::make_shared<Ramp>(initialization_seconds, Ramp::UP);
}

void ControllerInitState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  if (!controller->id_prob_->checkArmCoastingClearance(controller->joint_velocities_, dt)) {
    state_machine->setCurrentState(StateMachine::ANOMALY);
    return;
  }
  double ramp = ramp_->update(dt);
  controller->des_joint_positions_ = ramp * controller->robot_model_->getStandDownJointPostion() +
      (1.0 - ramp) * controller->joint_positions_init_;
  const auto arm_blend = samplePostureTransition(ramp, initialization_seconds, 0.0, 1.0);
  for (const auto& arm : controller->robot_model_->getArmNames()) {
    for (const auto index : controller->robot_model_->getLimbJointsIds(arm)) {
      const double initial = controller->joint_positions_init_(index);
      const double travel = controller->robot_model_->getStandDownJointPostion()(index) - initial;
      controller->des_joint_positions_(index) = initial + arm_blend.blend * travel;
      controller->des_joint_velocities_(index) = arm_blend.vertical_velocity * travel;
    }
  }
  controller->updateImpedance(controller->des_joint_positions_, controller->des_joint_velocities_);
  if (ramp >= 1.0)
    state_machine->setCurrentState(StateMachine::STANDING_UP);
}

void ControllerInitState::onEntry(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  controller->joint_positions_init_ = controller->joint_positions_;
  controller->des_joint_positions_ = controller->robot_model_->getStandDownJointPostion();
  controller->des_joint_velocities_.fill(0.0);
}

void ControllerInitState::onExit(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  controller->id_prob_->resetCartesianReferences();
  controller->id_prob_->reset();
  controller->state_estimator_->reset();
  ramp_->reset();
}

/////////////////////////////////// STANDING UP ///////////////////////////////////////////
ControllerStandingUpState::ControllerStandingUpState()
{
  ramp_ = std::make_shared<Ramp>(posture_transition_seconds,Ramp::UP);
}

void ControllerStandingUpState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  const bool has_arm = controller->robot_model_->getNumberArms() > 0;
  const bool require_support = controller->gait_generator_->requiresMeasuredTouchdown();
  controller->updateWpg(dt, !has_arm && !require_support);
  if (require_support && !support_acquired_) {
    const bool feet_supported = controller->state_estimator_->areAllFeetInContact();
    support_confirmation_time_ = feet_supported ? support_confirmation_time_ + dt : 0.0;
    support_acquired_ = support_confirmation_time_ >= stand_down_support_confirmation;
    loading_time_ += dt;

    if (!support_acquired_ && loading_time_ >= stand_up_loading_timeout) {
      state_machine->setCurrentState(StateMachine::ANOMALY);
      return;
    }
    const auto sample = samplePostureTransition(
      loading_time_ / stand_up_loading_seconds, stand_up_loading_seconds, 0.0, stand_up_loading_distance);
    const auto& feet = controller->robot_model_->getFootNames();
    const auto& normal = controller->terrain_estimator_->getTerrainNormal();
    for (std::size_t index = 0; index < feet.size(); ++index) {
      if (controller->state_estimator_->getContact(feet[index])) continue;
      auto pose = initial_foot_poses_[index];
      pose.translation() -= sample.height * normal;
      Eigen::Vector6d twist = Eigen::Vector6d::Zero();
      twist.head<3>() = -sample.vertical_velocity * normal;
      controller->id_prob_->setFootReference(feet[index], pose, twist, WORLD_FRAME_NAME);
    }
  }

  double ramp_step = has_arm ? dt * (posture_transition_seconds / arm_posture_transition_seconds) : dt;
  if (require_support && !support_acquired_) ramp_step = 0.0;
  const double ramp = ramp_->update(ramp_step);
  double posture_blend = ramp;
  double vertical_velocity = controller->foot_holds_planner_->getBaseLinearVelocityCmdZ();
  if (has_arm || require_support) {
    const auto sample = samplePostureTransition(
        ramp, has_arm ? arm_posture_transition_seconds : posture_transition_seconds,
        stand_up_starting_height_, stand_up_target_height_);
    posture_blend = sample.blend;
    desired_height_ = sample.height;
    vertical_velocity = sample.vertical_velocity;
  } else {
    desired_height_ = controller->terrain_estimator_->getTerrainPositionWorld().z() +
        ramp * controller->robot_model_->getStandUpHeight();
  }
  controller->des_joint_positions_ = posture_blend * controller->robot_model_->getStandUpJointPostion() +
      (1.0 - posture_blend) * controller->robot_model_->getStandDownJointPostion();

  rpy_ << 0.0, 0.0, desired_yaw_;
  rpyToRot(rpy_, R_);
  pos_ << controller->com_planner_->getComPosition().x(),
          controller->com_planner_->getComPosition().y(),
          desired_height_;
  vel_.setZero();
  vel_.z() = vertical_velocity;
  controller->updateBaseReferences(pos_, vel_, R_);
  const double stand_up_height = controller->robot_model_->getStandUpHeight();
  const double terrain_height = has_arm ? stand_up_target_height_ - stand_up_height : 0.0;
  const auto* estimator = controller->getStateEstimator();
  const bool reached_height = estimator->getBaseHeightInBasefoot() >= 0.95 * stand_up_height ||
      (ramp >= 1.0 && estimator->getBaseHeightInWorld() - terrain_height >= 0.95 * stand_up_height);
  if (!controller->updateSolver(controller->des_joint_positions_)) {
    state_machine->setCurrentState(StateMachine::ANOMALY);
  } else if (reached_height && (!(has_arm || require_support) || ramp >= 1.0)) {
    state_machine->setCurrentState(StateMachine::ACTIVE);
  }
}

void ControllerStandingUpState::onEntry(StateMachine *state_machine)
{
  R_.setIdentity();
  rpy_.setZero();
  vel_.setZero();
  pos_.setZero();
  ControllerCore* controller = state_machine->getController();
  desired_yaw_ = controller->robot_model_->getBaseRotationInWorldRPY().z();
  stand_up_starting_height_ = controller->robot_model_->getCurrentHeight();
  loading_time_ = support_confirmation_time_ = 0.0;
  support_acquired_ = false;
  if (controller->gait_generator_->requiresMeasuredTouchdown()) {
    const auto& feet = controller->robot_model_->getFootNames();
    for (std::size_t index = 0; index < feet.size(); ++index) {
      initial_foot_poses_[index] = controller->robot_model_->getFootPoseInWorld(feet[index]);
    }
  }
  stand_up_target_height_ = controller->terrain_estimator_->getTerrainPositionWorld().z() +
      controller->robot_model_->getStandUpHeight();
  desired_height_ = 0.0;
  controller->id_prob_->setControlMode(IDProblem::mode_t::WPG);
}

void ControllerStandingUpState::onExit(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  ramp_->reset();
}

/////////////////////////////////// ACTIVE ///////////////////////////////////////////
void ControllerActiveState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  if (controller->requested_mode_ != controller->current_mode_ &&
      controller->state_estimator_->areAllFeetInContact()) {
    controller->current_mode_ = controller->requested_mode_.load();
  }

  switch (controller->current_mode_) {
  case ControllerCore::mode_t::WPG:
    controller->updateWpg(dt);
    controller->id_prob_->setControlMode(IDProblem::mode_t::WPG);
    controller->previous_mode_ = ControllerCore::mode_t::WPG;
    break;
  case ControllerCore::mode_t::EXT:
    controller->foot_holds_planner_->update(dt, controller->robot_model_->getBasePoseInWorld().translation(),
                                            controller->robot_model_->getBaseRotationInWorldRPY());
    controller->id_prob_->setControlMode(IDProblem::mode_t::EXT);
    controller->previous_mode_ = ControllerCore::mode_t::EXT;
    break;
  case ControllerCore::mode_t::RESET:
    controller->foot_holds_planner_->setCmd(FootholdsPlanner::RESET_BASE);
    controller->updateWpg(dt);
    controller->id_prob_->setControlMode(IDProblem::mode_t::WPG);
    controller->previous_mode_ = ControllerCore::mode_t::RESET;
    pos_ << controller->com_planner_->getComPosition().x(),
            controller->com_planner_->getComPosition().y(),
            controller->foot_holds_planner_->getBaseHeight();
    R_ = controller->foot_holds_planner_->getBaseRotationReference();
    vel_.setZero();
    controller->updateBaseReferences(pos_, vel_, R_);
    if (controller->getRobotModel()->getCurrentHeight() >= controller->robot_model_->getStandUpHeight()) {
      state_machine->setCurrentState(StateMachine::ACTIVE);
      controller->requested_mode_ = ControllerCore::mode_t::WPG;
    }
    break;
  }

  if (controller->current_mode_ == ControllerCore::WPG &&
      controller->gait_generator_->hasTouchdownTimeout()) {
    PRINT_WARN_NAMED(state_machine->CLASS_NAME, "WPG touchdown search reached its travel limit");
    state_machine->setCurrentState(StateMachine::ANOMALY);
    return;
  }
  const bool coupled = controller->current_mode_ == ControllerCore::EXT &&
                       controller->id_prob_->hasCoupledReference();
  bool scheduled_support_confirmed = true;
  if (coupled) {
    const auto& feet = controller->robot_model_->getFootNames();
    const auto& reference = controller->id_prob_->getCoupledReference();
    const Eigen::Vector3d normal = controller->terrain_estimator_->getTerrainOrientationWorld().col(2);
    for (std::size_t index = 0; index < feet.size(); ++index) {
      auto& missing = coupled_missing_support_time_[index];
      const auto& foot = feet[index];
      const double height_error = normal.dot(
          controller->robot_model_->getFootPoseInWorld(foot).translation() - reference.foot_position[index]);
      const bool credible_support = controller->state_estimator_->getContact(foot) &&
                                    std::abs(height_error) <= coupled_foothold_height_tolerance;
      const bool missing_support = reference.contact[index] && !credible_support;
      missing = missing_support ? missing + dt : 0.0;
      scheduled_support_confirmed = scheduled_support_confirmed && !missing_support;
      if (missing >= coupled_missing_support_limit) {
        PRINT_WARN_NAMED(state_machine->CLASS_NAME, "Coupled MPC lost scheduled support at " << feet[index]);
        state_machine->setCurrentState(StateMachine::ANOMALY);
        return;
      }
    }
  } else {
    coupled_missing_support_time_.fill(0.0);
  }
  if (!controller->updateSolver(controller->robot_model_->getStandUpJointPostion()) ||
      !controller->performSafetyChecks()) {
    state_machine->setCurrentState(StateMachine::ANOMALY);
  }
  else if (controller->posture_ == ControllerCore::posture_t::DOWN)
  {
    if (coupled) {
      // The planner receives zero velocity while stop is pending. Keep the
      // complete coupled policy active until it has landed all four feet.
      const bool supported = controller->id_prob_->coupledReferenceIsStance() && scheduled_support_confirmed;
      controller->id_prob_->holdCoupledBaseHeight(supported);
      coupled_stop_support_time_ = supported ? coupled_stop_support_time_ + dt : 0.0;
      coupled_stop_wait_time_ += dt;
      if (coupled_stop_support_time_ < stand_down_support_confirmation) {
        if (coupled_stop_wait_time_ >= coupled_stop_support_wait_limit) {
          PRINT_WARN_NAMED(state_machine->CLASS_NAME, "Coupled stop did not recover four-foot support");
          state_machine->setCurrentState(StateMachine::ANOMALY);
        }
        return;
      }
      // WPG did not own the last footsteps. Seed its hold from the current
      // loaded foot positions and CoM before it takes over the lowering ramp.
      controller->foot_holds_planner_->reset();
      controller->foot_holds_planner_->initializeFeetPosition();
      controller->com_planner_->reset();
    }
    state_machine->setCurrentState(StateMachine::STANDING_DOWN);
  } else {
    if (coupled_stop_wait_time_ > 0.0) controller->id_prob_->holdCoupledBaseHeight(false);
    coupled_stop_wait_time_ = coupled_stop_support_time_ = 0.0;
  }
}

void ControllerActiveState::onEntry(StateMachine *state_machine)
{
  coupled_missing_support_time_.fill(0.0);
  coupled_stop_wait_time_ = coupled_stop_support_time_ = 0.0;
  R_.setIdentity();
  vel_.setZero();
  pos_.setZero();

  ControllerCore* controller = state_machine->getController();
  controller->id_prob_->resetCartesianReferences();
  controller->id_prob_->setArmReferencesEnabled(true);
  controller->foot_holds_planner_->reset();
  controller->com_planner_->reset();
  controller->state_estimator_->startContactComputation();
}

void ControllerActiveState::onExit(StateMachine *state_machine)
{
  state_machine->getController()->id_prob_->setArmReferencesEnabled(false);
}

/////////////////////////////////// STANDING DOWN ///////////////////////////////////////////
ControllerStandingDownState::ControllerStandingDownState()
{
  ramp_ = std::make_shared<Ramp>(posture_transition_seconds,Ramp::DOWN);
}

void ControllerStandingDownState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  const bool has_arm = controller->robot_model_->getNumberArms() > 0;
  const bool require_support = controller->gait_generator_->requiresMeasuredTouchdown();
  if (has_arm || require_support) {
    controller->foot_holds_planner_->setCmd(FootholdsPlanner::HOLD);
    controller->gait_generator_->deactivateSwing();
  }
  controller->updateWpg(dt, !has_arm && !require_support);
  if ((has_arm || require_support) && !support_established_) {
    const bool feet_supported = controller->gait_generator_->areAllFeetInStance() &&
                                controller->state_estimator_->areAllFeetInContact();
    stable_support_time_ = feet_supported ? stable_support_time_ + dt : 0.0;
    support_wait_time_ += dt;
    support_established_ = require_support ? stable_support_time_ >= stand_down_support_confirmation : feet_supported;
    if (require_support && (controller->gait_generator_->hasTouchdownTimeout() ||
                            support_wait_time_ >= stand_down_support_wait_limit)) {
      PRINT_WARN_NAMED(state_machine->CLASS_NAME, "Stand-down aborted before stable support");
      state_machine->setCurrentState(StateMachine::ANOMALY);
      return;
    }
  }
  double ramp_step = has_arm ? dt * (posture_transition_seconds / arm_posture_transition_seconds) : dt;
  if ((has_arm || require_support) && !support_established_) {
    ramp_step = 0.0;
  }
  const double ramp = ramp_->update(ramp_step);
  double stand_down_blend = ramp;
  double vertical_velocity = -controller->foot_holds_planner_->getBaseLinearVelocityCmdZ();
  if (has_arm) {
    const auto sample = samplePostureTransition(
        1.0 - ramp, arm_posture_transition_seconds, stand_down_starting_height_, stand_down_target_height_);
    stand_down_blend = sample.blend;
    desired_height_ = sample.height;
    vertical_velocity = sample.vertical_velocity;
  } else {
    desired_height_ = ramp * stand_down_starting_height_;
  }
  controller->des_joint_positions_ = (1.0 - stand_down_blend) * controller->robot_model_->getStandUpJointPostion() +
      stand_down_blend * controller->robot_model_->getStandDownJointPostion();
  if (has_arm) {
    for (const auto& name : controller->robot_model_->getArmNames()) {
      for (const auto index : controller->robot_model_->getLimbJointsIds(name)) {
        const double initial = controller->joint_positions_init_(index);
        const double target = controller->robot_model_->getStandDownJointPostion()(index);
        controller->des_joint_positions_(index) = (1.0 - stand_down_blend) * initial + stand_down_blend * target;
      }
    }
  }
  rpy_ << 0.0, 0.0, controller->robot_model_->getBaseRotationInWorldRPY().z();
  rpyToRot(rpy_, R_);
  pos_ << controller->com_planner_->getComPosition().x(),
          controller->com_planner_->getComPosition().y(),
          desired_height_;
  vel_.setZero();
  vel_.z() = vertical_velocity;
  controller->updateBaseReferences(pos_, vel_, R_);
  if (!controller->updateSolver(controller->des_joint_positions_)) {
    state_machine->setCurrentState(StateMachine::ANOMALY);
  } else if (has_arm ? ramp <= 0.0 : desired_height_ <= EPS) {
    if (controller->poweredParkEnabled()) {
      if (!controller->state_estimator_->areAllFeetInContact() || !controller->armJointsClearOfStops()) {
        controller->des_joint_efforts_solver_.setZero();
        state_machine->setCurrentState(StateMachine::ANOMALY);
        return;
      }
      controller->current_mode_ = controller->requested_mode_ = controller->previous_mode_ = ControllerCore::WPG;
      state_machine->setCurrentState(StateMachine::PARKED);
    } else {
      state_machine->setCurrentState(StateMachine::IDLE);
    }
  }
}

void ControllerStandingDownState::onEntry(StateMachine *state_machine)
{
  R_.setIdentity();
  rpy_.setZero();
  vel_.setZero();
  pos_.setZero();
  desired_height_ = 0.0;
  ControllerCore* controller = state_machine->getController();
  controller->joint_positions_init_ = controller->joint_positions_;
  support_established_ = false;
  stable_support_time_ = support_wait_time_ = 0.0;
  stand_down_starting_height_ = controller->getRobotModel()->getCurrentHeight();
  if (controller->gait_generator_->requiresMeasuredTouchdown()) {
    // Hold the preceding waist command while waiting for the swing feet.
    // Switching to the measured height here could step the reference down.
    Eigen::Affine3d previous_reference;
    controller->id_prob_->getWaistTask()->getReference(previous_reference);
    stand_down_starting_height_ = previous_reference.translation().z();
  }
  const double terrain_height = controller->terrain_estimator_->getTerrainPositionWorld().z();
  stand_down_target_height_ = std::min(
      stand_down_starting_height_, terrain_height + controller->robot_model_->getStandDownHeight());
  controller->id_prob_->setControlMode(IDProblem::mode_t::WPG,
      controller->current_mode_ == ControllerCore::EXT && controller->gait_generator_->requiresMeasuredTouchdown());
}

void ControllerStandingDownState::onExit(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  ramp_->reset();
  if (state_machine->getCurrentState() != StateMachine::PARKED) {
    controller->state_estimator_->stopContactComputation();
  }
}

void ControllerParkedState::onEntry(StateMachine* state_machine)
{
  settled_duration_ = missing_support_duration_ = 0.0;
  auto* controller = state_machine->getController();
  controller->id_prob_->resetCartesianReferences();
  controller->id_prob_->reportSolveTiming();
}

void ControllerParkedState::updateStateMachine(StateMachine* state_machine, const double& dt)
{
  auto* controller = state_machine->getController();
  const bool supported = controller->state_estimator_->areAllFeetInContact();
  missing_support_duration_ = supported ? 0.0 : missing_support_duration_ + dt;
  if (missing_support_duration_ >= park_missing_support_limit ||
      !controller->armJointsClearOfStops() ||
      !controller->updateSolver(controller->robot_model_->getStandDownJointPostion()) ||
      !controller->performSafetyChecks()) {
    controller->des_joint_efforts_solver_.setZero();
    state_machine->setCurrentState(StateMachine::ANOMALY);
    return;
  }
  const bool settled = supported &&
      controller->id_prob_->armJointSpeedsSettled(controller->joint_velocities_) &&
      !controller->robot_model_->isRobotFalling(dt);
  settled_duration_ = settled ? std::min(arm_settling_seconds, settled_duration_ + dt) : 0.0;
  if (controller->posture_ == ControllerCore::UP && settled_duration_ >= arm_settling_seconds) {
    state_machine->setCurrentState(StateMachine::STANDING_UP);
  }
}

/////////////////////////////////// ANOMALY ///////////////////////////////////////////
void ControllerAnomalyState::updateStateMachine(StateMachine* state_machine, const double& dt) {
  ControllerCore* controller = state_machine->getController();
  // Discard posture requests on every fault cycle, before exposing IDLE. A
  // fresh request after IDLE must survive the deferred ANOMALY exit callback.
  controller->posture_ = ControllerCore::posture_t::DOWN;
  controller->des_joint_positions_ = controller->robot_model_->getStandDownJointPostion();
  controller->updateImpedance(controller->des_joint_positions_, controller->des_joint_velocities_);
  // A fault disables the arm's effort while the existing leg recovery runs.
  for (const auto& arm : controller->robot_model_->getArmNames()) {
    for (const auto index : controller->robot_model_->getLimbJointsIds(arm)) {
      controller->des_joint_efforts_impedance_(index) = 0.0;
    }
  }
  if (!controller->getRobotModel()->isRobotFalling(dt)) {
    state_machine->setCurrentState(StateMachine::IDLE);
  }
}

void ControllerAnomalyState::onEntry(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  controller->des_joint_velocities_.fill(0.0);
}

void ControllerAnomalyState::onExit(StateMachine *state_machine)
{
  ControllerCore* controller = state_machine->getController();
  controller->terrain_estimator_->reset();
  controller->state_estimator_->stopContactComputation();
}
