/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) Gennaro Raiola
 */

#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include <memory>
#include <vector>
#include <map>
#include <atomic>
#include <array>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <wolf_controller_core/common.h>
#include <wolf_controller_utils/tools.h>

namespace wolf_controller {

class ControllerCore;
class StateMachine;

class State {
public:
  typedef std::shared_ptr<State> Ptr;

  virtual ~State() = default;
  virtual void updateStateMachine(StateMachine* state_machine, const double& dt) = 0;
  virtual void onEntry(StateMachine* state_machine) {};
  virtual void onExit(StateMachine* state_machine) {};
};

class ControllerIdleState : public State {
public:
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
private:
  double settled_duration_{0.0};
};

class ControllerInitState : public State {
public:
  ControllerInitState();
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
private:
  wolf_controller_utils::Ramp::Ptr ramp_;
};

class ControllerStandingUpState : public State {
public:
  ControllerStandingUpState();
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
private:
  wolf_controller_utils::Ramp::Ptr ramp_;
  Eigen::Vector3d rpy_;
  Eigen::Matrix3d R_;
  Eigen::Vector3d vel_;
  Eigen::Vector3d pos_;
  double desired_height_;
  double desired_yaw_;
  double stand_up_starting_height_;
  double stand_up_target_height_;
  std::array<Eigen::Affine3d, N_LEGS> initial_foot_poses_;
  double loading_time_{0.0};
  double support_confirmation_time_{0.0};
  bool support_acquired_{false};
};

class ControllerActiveState : public State {
public:
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
private:
  Eigen::Matrix3d R_;
  Eigen::Vector3d pos_;
  Eigen::Vector3d vel_;
  std::array<double, N_LEGS> coupled_missing_support_time_{};
  double coupled_stop_wait_time_{0.0};
  double coupled_stop_support_time_{0.0};
};

class ControllerStandingDownState : public State {
public:
  ControllerStandingDownState();
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
private:
  wolf_controller_utils::Ramp::Ptr ramp_;
  Eigen::Vector3d rpy_;
  Eigen::Matrix3d R_;
  Eigen::Vector3d pos_;
  Eigen::Vector3d vel_;
  double desired_height_;
  double stand_down_starting_height_;
  double stand_down_target_height_;
  bool support_established_{false};
  double stable_support_time_{0.0};
  double support_wait_time_{0.0};
};

class ControllerAnomalyState : public State {
public:
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  virtual void onEntry(StateMachine* state_machine) override;
  virtual void onExit(StateMachine* state_machine) override;
};

class ControllerParkedState : public State {
public:
  void updateStateMachine(StateMachine* state_machine, const double& dt) override;
  void onEntry(StateMachine* state_machine) override;
private:
  double settled_duration_{0.0};
  double missing_support_duration_{0.0};
};

class StateMachine
{
public:

  const std::string CLASS_NAME = "StateMachine";

  typedef std::shared_ptr<StateMachine> Ptr;

  typedef std::shared_ptr<const StateMachine> ConstPtr;

  enum states_t {IDLE,INIT,ANOMALY,STANDING_UP,STANDING_DOWN,ACTIVE,PARKED,N_STATES};

  StateMachine(ControllerCore* controller);

  void updateStateMachine(const double& dt);

  void setCurrentState(states_t state);

  states_t getCurrentState();

  states_t getPreviousState();

  std::string getStateAsString();

  std::vector<std::string> getStatesAsString();

  ControllerCore* getController();

private:

  std::atomic<bool> state_changed_;
  ControllerCore* controller_;
  std::atomic<states_t> current_state_;
  std::atomic<states_t> previous_state_;
  std::string current_state_str_;
  std::map<states_t,State::Ptr> states_;

};

}

#endif
