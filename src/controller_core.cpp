/**
 * @file controller.cpp
 * @author Gennaro Raiola
 * @date 12 June, 2019
 * @brief This file contains the constructor, destructor, init, stopping and other facilities for the
 * WoLF controller.
 */

// WoLF
#include <wolf_controller_core/controller_core.h>
#include <wolf_controller_core/state_machine.h>

// WoLF controller utils
#include <wolf_controller_utils/tools.h>
#include <wolf_wbid/core/quadruped_robot_rbdl.h>

#include <stdexcept>
using namespace wolf_controller_utils;
using namespace wolf_wbid;

namespace wolf_controller {

namespace {
std::atomic<bool> process_core_claimed{false};
}

struct ControllerCore::ProcessLease {
  ProcessLease() {
    bool expected = false;
    if (!process_core_claimed.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
      throw std::logic_error("Only one WoLF ControllerCore is supported per process; run each robot in a separate process, including Gazebo");
  }
  ~ProcessLease() { process_core_claimed.store(false, std::memory_order_release); }
};

std::vector<std::string> _dof_names = {}; // To be loaded from the robot model
std::vector<std::string> _cartesian_names = {"x","y","z","roll","pitch","yaw"}; // This is our standard cartesian dofs order
std::vector<std::string> _xyz = {"x","y","z"};
std::vector<std::string> _rpy = {"roll","pitch","yaw"};
std::vector<std::string> _joints_prefix = {"haa","hfe","kfe"};
std::vector<std::string> _legs_prefix = {"lf","lh","rf","rh"};
double _period = 0.001;
std::string _robot_name         = "";
std::string _robot_model_name   = "";
std::string _tf_prefix          = "";

std::string enumToString(ControllerCore::mode_t mode)
{
  std::string ret = "WPG";
  switch (mode)
  {
  case ControllerCore::mode_t::WPG:
    ret = "WPG";
    break;

  case ControllerCore::mode_t::EXT:
    ret = "EXT";
    break;

  case ControllerCore::mode_t::RESET:
    ret = "RESET";
    break;
  };
  return ret;
}

ControllerCore::ControllerCore()
  :process_lease_(std::make_unique<ProcessLease>())
  ,current_mode_(WPG)
  ,requested_mode_(WPG)
  ,previous_mode_(WPG)
  ,posture_(DOWN)
{
}

ControllerCore::~ControllerCore()
{
}

bool ControllerCore::init(const double& period, const std::string& urdf, const std::string& srdf, const std::string& robot_name)
{
  PRINT_INFO_NAMED(CLASS_NAME,"Initialize");

  _period = period_ = period;

  robot_name_ = robot_name;

  _robot_name = robot_name_;

  // Create the robot model
  robot_model_ = std::make_shared<wolf_wbid::QuadrupedRobotRBDL>(robot_name,urdf,srdf);
  n_joints_    = robot_model_->getJointNum();
  joint_names_ = robot_model_->getJointNames();

  PRINT_INFO_NAMED(CLASS_NAME,"Number of joints: "<<n_joints_);

  _robot_model_name = robot_model_->getRobotModelName();

  PRINT_INFO_NAMED(CLASS_NAME,"Robot model name: "<<_robot_model_name);

  // Resize the variables
  joint_positions_.resize(static_cast<Eigen::Index>(n_joints_));
  joint_positions_init_.resize(static_cast<Eigen::Index>(n_joints_));
  joint_velocities_.resize(static_cast<Eigen::Index>(n_joints_));
  joint_velocities_filt_.resize(static_cast<Eigen::Index>(n_joints_));
  joint_accellerations_.resize(static_cast<Eigen::Index>(n_joints_));
  joint_efforts_.resize(static_cast<Eigen::Index>(n_joints_));
  des_joint_positions_.resize(static_cast<Eigen::Index>(n_joints_));
  des_joint_velocities_.resize(static_cast<Eigen::Index>(n_joints_));
  des_joint_efforts_.resize(static_cast<Eigen::Index>(n_joints_));
  des_joint_efforts_solver_.resize(static_cast<Eigen::Index>(n_joints_));
  des_joint_efforts_impedance_.resize(static_cast<Eigen::Index>(n_joints_));
  des_contact_forces_.resize(robot_model_->getContactNames().size(),Eigen::Vector6d::Zero());
  des_contact_states_.resize(robot_model_->getContactNames().size(),false);

  // Initializations
  joint_positions_.fill(0.0);
  joint_velocities_.fill(0.0);
  joint_velocities_filt_.fill(0.0);
  joint_accellerations_.fill(0.0);
  joint_efforts_.fill(0.0);
  des_joint_positions_.fill(0.0);
  des_joint_velocities_.fill(0.0);
  des_joint_efforts_.fill(0.0);
  des_joint_efforts_impedance_.fill(0.0);
  des_joint_efforts_solver_.fill(0.0);
  imu_orientation_.setIdentity();
  imu_gyroscope_.fill(0.0);
  imu_accelerometer_.fill(0.0);
  imu_gyroscope_filt_.fill(0.0);
  imu_accelerometer_filt_.fill(0.0);

  state_machine_ = std::make_shared<StateMachine>(this);

  PRINT_INFO_NAMED(CLASS_NAME,"State machine created");

  state_estimator_   = std::make_shared<StateEstimator>(state_machine_,robot_model_, period_);

  PRINT_INFO_NAMED(CLASS_NAME,"State estimator created");

  terrain_estimator_ = std::make_shared<TerrainEstimator>(state_estimator_,robot_model_);
  terrain_estimator_->setMaxRoll(M_PI);
  terrain_estimator_->setMinRoll(-M_PI);
  terrain_estimator_->setMaxPitch(M_PI);
  terrain_estimator_->setMinPitch(-M_PI);

  PRINT_INFO_NAMED(CLASS_NAME,"Terrain estimator created");

  gait_generator_ = std::make_shared<GaitGenerator>(robot_model_->getFootNames(),Gait::TROT);

  PRINT_INFO_NAMED(CLASS_NAME,"Gait generator created");

  com_planner_ = std::make_shared<ComPlanner>(robot_model_,gait_generator_,terrain_estimator_);

  PRINT_INFO_NAMED(CLASS_NAME,"CoM planner created");

  foot_holds_planner_ = std::make_shared<FootholdsPlanner>(state_machine_,com_planner_,gait_generator_,robot_model_);

  PRINT_INFO_NAMED(CLASS_NAME,"Footholds planner created");

  impedance_     = std::make_shared<Impedance>(state_estimator_,robot_model_);
  impedance_->startInertiaCompensation(false);

  PRINT_INFO_NAMED(CLASS_NAME,"Impedance created");

  id_prob_ = std::make_unique<IDProblem>(robot_model_);
  //id_prob_->enableDebug(true);
  //id_prob_->setDebugMask(wolf_wbid::IDProblem::DBG_ALL);

  PRINT_INFO_NAMED(CLASS_NAME,"Inverse dynamics problem created");

  solver_failures_cnt_   = std::make_shared<Counter>(static_cast<int>(std::ceil(0.5 / period_)));
  contact_failures_cnt_  = std::make_shared<Counter>(static_cast<int>(std::ceil(0.5 / period_)));
  for(unsigned int i=0;i<joint_velocities_.size();i++)
    velocity_lims_failures_cnt_.push_back(std::make_shared<Counter>(static_cast<int>(std::ceil(0.5 / period_))));


  PRINT_INFO_NAMED(CLASS_NAME,"Initialization done!");

  return true;
}

bool ControllerCore::setFrictionConesMu(const double& mu)
{
  if(id_prob_)
  {
    if(mu>=0.0 && mu<=1.0)
    {
      id_prob_->setFrictionConesMu(mu);
      PRINT_INFO_NAMED(CLASS_NAME,"Set mu to: "<<mu);
    }
    else
    {
      PRINT_WARN_NAMED(CLASS_NAME,"Mu has to be between 0 and 1!");
      return false;
    }
  }
  else
  {
    PRINT_WARN_NAMED(CLASS_NAME,"Did you press start?");
    return false;
  }
  return true;
}


void ControllerCore::setCutoffFreqQdot(const double &hz)
{
  if(hz >= 0.0)
  {
    qdot_filter_.setOmega(2.0*M_PI*hz);
    PRINT_INFO_NAMED(CLASS_NAME,"Set cutoff frequency for qdot filter at "<< hz);
  }
  else
    PRINT_WARN_NAMED(CLASS_NAME,"Cutoff frequency has to be >= 0.0 [Hz]!");
}

void ControllerCore::setCutoffFreqGyroscope(const double &hz)
{
  if(hz >= 0.0)
  {
    imu_gyroscope_filter_.setOmega(2.0*M_PI*hz);
    PRINT_INFO_NAMED(CLASS_NAME,"Set cutoff frequency for imu gyroscope filter at "<< hz);
  }
  else
    PRINT_WARN_NAMED(CLASS_NAME,"Cutoff frequency has to be >= 0.0 [Hz]!");
}

void ControllerCore::setCutoffFreqAccelerometer(const double &hz)
{
  if(hz >= 0.0)
  {
    imu_accelerometer_filter_.setOmega(2.0*M_PI*hz);
    PRINT_INFO_NAMED(CLASS_NAME,"Set cutoff frequency for imu accelerometer filter at "<< hz);
  }
  else
    PRINT_WARN_NAMED(CLASS_NAME,"Cutoff frequency has to be >= 0.0 [Hz]!");
}

bool ControllerCore::setSwingFrequency(const double& swing_frequency)
{
  const std::vector<std::string>& foot_names = robot_model_->getFootNames();
  if(gait_generator_)
  {
    for(unsigned int i=0; i < foot_names.size(); i++)
      gait_generator_->setSwingFrequency(foot_names[i],swing_frequency);
    PRINT_INFO_NAMED(CLASS_NAME,"Set swing frequency to "<< swing_frequency);
  }
  else
  {
    PRINT_WARN_NAMED(CLASS_NAME,"gait_generator not initialized yet.");
    return false;
  }
  return true;
}

bool ControllerCore::setStepHeight(const double& step_height)
{
  if(foot_holds_planner_)
    foot_holds_planner_->setStepHeight(step_height);
  else
  {
    PRINT_WARN_NAMED(CLASS_NAME,"foot_holds_planner not initialized yet.");
    return false;
  }
  return true;
}

bool ControllerCore::selectControlMode(const std::string& mode)
{
  if(mode == "WPG")
    requested_mode_ = ControllerCore::mode_t::WPG;
  else if(mode == "EXT") {
    if (robot_model_ && robot_model_->getNumberArms() != 0 &&
        (!id_prob_ || !id_prob_->hasCoupledReference())) {
      PRINT_WARN_NAMED(CLASS_NAME, "EXT requires a supported planner contract for the configured arm");
      return false;
    }
    requested_mode_ = ControllerCore::mode_t::EXT;
  }
  else if(mode == "RESET")
    requested_mode_ = ControllerCore::mode_t::RESET;
  else
  {
    PRINT_ERROR_NAMED(CLASS_NAME,"Wrong control mode!");
    return false;
  }
  PRINT_INFO_NAMED(CLASS_NAME,"Selected control mode "<< mode);

  return true;
}

unsigned int ControllerCore::getControlMode()
{
  return current_mode_;
}

void ControllerCore::switchControlMode()
{
  selectControlMode(requested_mode_ == ControllerCore::mode_t::WPG ? "EXT" : "WPG");
}

bool ControllerCore::selectPosture(const std::string& posture)
{
  if(posture == "UP")
  {
    posture_ = ControllerCore::posture_t::UP;
  }
  else if(posture == "DOWN")
    posture_ = ControllerCore::posture_t::DOWN;
  else
  {
    PRINT_ERROR_NAMED(CLASS_NAME,"Wrong posture!");
    return false;
  }
  PRINT_INFO_NAMED(CLASS_NAME,"Selected posture "<< posture);

  return true;
}

ControllerCore::posture_t ControllerCore::getPosture()
{
  return posture_;
}

void ControllerCore::switchPosture()
{
  if(posture_ == ControllerCore::posture_t::UP)
    posture_ = ControllerCore::posture_t::DOWN;
  else
    posture_ = ControllerCore::posture_t::UP;
}

void ControllerCore::standUp(bool stand_up)
{
  if(stand_up)
    posture_ = ControllerCore::posture_t::UP;
  else
    posture_ = ControllerCore::posture_t::DOWN;
}

void ControllerCore::resetBase()
{
  requested_mode_ = ControllerCore::mode_t::RESET;
}

void ControllerCore::enablePoweredPark(bool enabled)
{
  if (enabled && (robot_model_->getNumberArms() != 1 || !gait_generator_->requiresMeasuredTouchdown())) {
    throw std::invalid_argument("Powered park requires an arm and measured foot support");
  }
  powered_park_enabled_ = enabled;
}

void ControllerCore::emergencyStop()
{
  state_machine_->setCurrentState(StateMachine::ANOMALY);
}

bool ControllerCore::selectGait(const std::string& gait)
{
  if(gait_generator_)
  {
    if(gait == "TROT")
      gait_generator_->setGaitType(Gait::gait_t::TROT);
    else if(gait == "CRAWL")
      gait_generator_->setGaitType(Gait::gait_t::CRAWL);
    else
    {
      PRINT_ERROR_NAMED(CLASS_NAME,"Wrong gait!");
      return false;
    }
    PRINT_INFO_NAMED(CLASS_NAME,"Selected gait "<< gait);
  }
  return true;
}

void ControllerCore::switchGait()
{
  if(gait_generator_)
  {
    gait_generator_->switchGait();
  }
  else
    PRINT_WARN_NAMED(CLASS_NAME,"GaitGenerator not ready yet!");
}

bool ControllerCore::setDutyFactor(const double& duty_factor)
{
  if(duty_factor>=0.0 && duty_factor<=1.0 && gait_generator_)
  {
    gait_generator_->setDutyFactor(duty_factor);
    PRINT_INFO_NAMED(CLASS_NAME,"setDutyFactor: set the duty factor to "<<duty_factor);
    return true;
  }
  else
  {
    PRINT_WARN_NAMED(CLASS_NAME,"setDutyFactor: duty factor has to be between 0 and 1!");
    return false;
  }
}

void ControllerCore::setJointState(const Eigen::VectorXd& pos, const Eigen::VectorXd& vel, const Eigen::VectorXd& acc, const Eigen::VectorXd& effort)
{
  const int actuated_joints = n_joints_ - FLOATING_BASE_DOFS;
  if (actuated_joints < 0 || pos.size() != actuated_joints || vel.size() != actuated_joints ||
      acc.size() != actuated_joints || effort.size() != actuated_joints)
  {
    throw std::invalid_argument("setJointState requires one value per actuated joint in each input");
  }
  joint_positions_.tail(actuated_joints) = pos;
  joint_velocities_.tail(actuated_joints) = vel;
  joint_accellerations_.tail(actuated_joints) = acc;
  joint_efforts_.tail(actuated_joints) = effort;
}

void ControllerCore::setJointPosition(const unsigned int &i, const double &value)
{
  joint_positions_(i) = value;
}

void ControllerCore::setJointVelocity(const unsigned int &i, const double &value)
{
  joint_velocities_(i) = value;
}

void ControllerCore::setJointAcceleration(const unsigned int &i, const double &value)
{
  joint_accellerations_(i) = value;
}

void ControllerCore::setJointEffort(const unsigned int &i, const double &value)
{
  joint_efforts_(i) = value;
}

void ControllerCore::setImu(const Eigen::Quaterniond& q, const Eigen::Vector3d& gyro, const Eigen::Vector3d& acc)
{
  imu_accelerometer_ = acc;
  imu_gyroscope_     = gyro;
  imu_orientation_   = q;
}

void ControllerCore::setImuOrientation(const Eigen::Quaterniond& q)
{
  imu_orientation_ = q;
}

void ControllerCore::setImuGyroscope(const Eigen::Vector3d& gyro)
{
  imu_gyroscope_ = gyro;
}

void ControllerCore::setImuAccelerometer(const Eigen::Vector3d& acc)
{
  imu_accelerometer_ = acc;
}

void ControllerCore::setExtEstimatedState(const Eigen::Vector3d& lin_pos,
                                          const Eigen::Vector3d& lin_vel,
                                          const Eigen::Vector3d& lin_acc,
                                          const Eigen::Quaterniond& q,
                                          const Eigen::Vector3d& ang_vel)
{
  // Linear
  state_estimator_->setGroundTruthBasePosition(lin_pos);
  state_estimator_->setGroundTruthBaseLinearVelocity(lin_vel);
  state_estimator_->setGroundTruthBaseLinearAcceleration(lin_acc);
  // Orientation
  state_estimator_->setGroundTruthBaseOrientation(q);
  state_estimator_->setGroundTruthBaseAngularVelocity(ang_vel);
}

void ControllerCore::setExtEstimatedContactStates(const std::map<std::string,std::pair<bool,Eigen::Vector3d> >& states)
{
  for(const auto& tmp : states)
  {
    state_estimator_->setContactForce(tmp.first,tmp.second.second);
    state_estimator_->setContactState(tmp.first,tmp.second.first);
  }
}

void ControllerCore::setExtEstimatedContactState(const std::string& contact_name, const bool& state, const Eigen::Vector3d& force)
{
  state_estimator_->setContactForce(contact_name,force);
  state_estimator_->setContactState(contact_name,state);
}

void ControllerCore::updateStateEstimator(const double& dt)
{
  state_estimator_->setJointPosition(joint_positions_);
  state_estimator_->setJointVelocity(joint_velocities_filt_);
  state_estimator_->setJointEffort(joint_efforts_);
  state_estimator_->setImuOrientation(imu_orientation_);
  state_estimator_->setImuGyroscope(imu_gyroscope_filt_);
  state_estimator_->setImuAccelerometer(imu_accelerometer_filt_);

  const std::vector<std::string>& foot_names = robot_model_->getFootNames();
  const auto state = state_machine_->getCurrentState();
  const bool coupled = state == StateMachine::ACTIVE && current_mode_ == EXT && id_prob_->hasCoupledReference();
  for(unsigned int i = 0; i<foot_names.size(); i++)
  {
    state_estimator_->setDesiredContactForce(foot_names[i],des_contact_forces_[i].head(3));
    state_estimator_->setDesiredContactState(foot_names[i],des_contact_states_[i]);
    if (gait_generator_->requiresMeasuredTouchdown()) {
      const auto& foot = foot_names[i];
      const bool wpg = (current_mode_ == WPG && state == StateMachine::ACTIVE) ||
                       state == StateMachine::STANDING_DOWN;
      const bool seeking = wpg && gait_generator_->isSeekingTouchdown(foot);
      if (coupled) {
        const Eigen::Vector3d normal = terrain_estimator_->getTerrainOrientationWorld().col(2);
        const double height = normal.dot(robot_model_->getFootPoseInWorld(foot).translation());
        auto& stance_height = coupled_stance_foot_height_[i];
        auto& swing_peak = coupled_swing_peak_height_[i];
        auto& lifted = coupled_foot_lifted_[i];
        constexpr double liftoff_height = 0.003;
        constexpr double approach_height = 0.008;
        constexpr double descending_acquisition_height = 0.015;
        constexpr double descent_from_peak = 0.005;
        const bool height_available = stance_height && std::isfinite(height);
        const double rise = height_available ? height - *stance_height : 0.0;
        const bool confirmed = state_estimator_->getContact(foot);
        const auto& reference = id_prob_->getCoupledReference();
        if (reference.contact[i]) {
          if (confirmed) {
            stance_height = std::isfinite(height) ? std::optional<double>(height) : std::nullopt;
          } else {
            // Use the light-contact acquisition band near the last support
            // plane until the foot confirms load. Never force contact from
            // the planned stance or from a position measurement alone.
            state_estimator_->setContactPreload(foot, height_available && rise < approach_height);
          }
          swing_peak = 0.0;
          lifted = false;
        } else {
          // The foot can unload before it rises and touch down before the
          // schedule switches. Use the light-contact band near the support
          // plane on either edge. Normal force still decides contact.
          swing_peak = std::max(swing_peak, rise);
          lifted = lifted || (height_available && rise >= liftoff_height);
          const bool descending_to_support = lifted && swing_peak - rise >= descent_from_peak &&
                                             rise < descending_acquisition_height;
          // Keep the light band through the reference's descent, including
          // after the first force confirmation while the foot is still lightly loaded.
          const bool planned_descent = reference.foot_velocity[i].dot(normal) < -0.02;
          state_estimator_->setContactPreload(foot,
              (height_available && ((!lifted && confirmed) || descending_to_support)) || planned_descent);
        }
        state_estimator_->setFootUnloading(foot, lifted);
        continue;
      }
      coupled_stance_foot_height_[i].reset();
      coupled_swing_peak_height_[i] = 0.0;
      coupled_foot_lifted_[i] = false;
      state_estimator_->setFootUnloading(foot, wpg && gait_generator_->isSwinging(foot) && !seeking);
      // A foot may unload while remaining in stance on uneven ground. Let
      // measured light contact rebuild support before requiring loaded force.
      const bool unconfirmed_stance = wpg && gait_generator_->isInStance(foot) &&
                                      !state_estimator_->getContact(foot);
      if (seeking || unconfirmed_stance) state_estimator_->allowContactPreload(foot);
    }
  }
  state_estimator_->update(dt);
}

void ControllerCore::updateTerrainEstimator(const double &dt)
{
  // Update the terrain estimator
  terrain_estimator_->computeTerrainEstimation(dt);
}

void ControllerCore::updateStateMachine(const double &dt)
{
  state_machine_->updateStateMachine(dt);
}

void ControllerCore::reset()
{
  // State estimator
  // Be sure to start the solver and the contact estimation when the robot is grounded.
  state_estimator_->resetGyroscopeIntegration();
  state_estimator_->startContactComputation();
  // Terrain Estimator
  terrain_estimator_->reset();
  // Footholds planner with gait generator
  foot_holds_planner_->reset();
  foot_holds_planner_->setBasePosition(state_estimator_->getFloatingBasePosition());
  foot_holds_planner_->setDefaultBasePosition(Eigen::Vector3d(0.0,0.0,robot_model_->getStandUpHeight()));
  foot_holds_planner_->setBaseOrientation(state_estimator_->getFloatingBaseOrientationRPY());
  foot_holds_planner_->setDefaultBaseOrientation(Eigen::Vector3d(0.0,0.0,0.0));
  foot_holds_planner_->initializeFeetPosition();
  // CoM planner
  com_planner_->reset();
  // Filters
  imu_gyroscope_filter_.setTimeStep(period_);
  imu_accelerometer_filter_.setTimeStep(period_);
  qdot_filter_.setTimeStep(period_);
  // Counters for safety checks
  contact_failures_cnt_->reset();
  solver_failures_cnt_->reset();
  for(unsigned int i=0;i<velocity_lims_failures_cnt_.size();i++)
    velocity_lims_failures_cnt_[i]->reset();
  // Control torques
  des_joint_efforts_.fill(0.0);
  des_joint_efforts_solver_.fill(0.0);
  des_joint_efforts_impedance_.fill(0.0);
  // Fill initial joint positions
  joint_positions_init_ = joint_positions_;

  current_mode_ = requested_mode_ = previous_mode_ = WPG;
}

void ControllerCore::updateWpg(const double& dt, bool update_body_references)
{
  const std::vector<std::string>& foot_names = robot_model_->getFootNames();

  // Update the gait generator contact state
  for(unsigned int i = 0; i<foot_names.size(); i++)
    gait_generator_->setContactState(foot_names[i],state_estimator_->getContact(foot_names[i]),state_estimator_->getContactForce(foot_names[i]));

  // Update the footholds planner
  foot_holds_planner_->setTerrainTransform(terrain_estimator_->getTerrainPoseWorld());
  foot_holds_planner_->update(dt);

  // Update the CoM position and velocity reference
  //com_planner_->update(dt);

  // Update the base references based on the com desired position
  if (update_body_references)
    updateBaseReferences(com_planner_->getComPosition(), com_planner_->getComVelocity(),
                         foot_holds_planner_->getBaseRotationReference());

  // The arm WPG stack converts each reference in the foot task's current frame.
  const bool contact_confirmed_support = gait_generator_->requiresMeasuredTouchdown();
  const bool set_frame_first = contact_confirmed_support || robot_model_->getNumberArms() > 0;
  for (const auto& foot : foot_names) {
    const auto set_reference = [&] {
      id_prob_->setFootReference(foot, gait_generator_->getReference(foot),
                                 gait_generator_->getReferenceDot(foot), WORLD_FRAME_NAME);
    };
    if (!set_frame_first) set_reference();
    if (gait_generator_->isSwinging(foot) ||
        (contact_confirmed_support && !state_estimator_->getContact(foot))) {
      id_prob_->swingWithFoot(foot, robot_model_->getBaseLinkName());
    } else {
      id_prob_->stanceWithFoot(foot, WORLD_FRAME_NAME);
    }
    if (set_frame_first) set_reference();
  }
}

void ControllerCore::updateBaseReferences(const Eigen::Vector3d &com_pos_ref, const Eigen::Vector3d &com_vel_ref, const Eigen::Matrix3d &orientation_ref)
{
  // Set the pose reference for the waist
  id_prob_->setWaistReference(orientation_ref,com_pos_ref.z(),com_vel_ref.z());
  // The WPG expresses the vertical reference at the base origin.
  // Convert it for the arm profile's CoM task, including moving payload mass.
  Eigen::Vector3d center_position = com_pos_ref;
  Eigen::Vector3d center_velocity = com_vel_ref;
  if (robot_model_->getNumberArms() > 0 || gait_generator_->requiresMeasuredTouchdown()) {
    Eigen::Vector3d center_of_mass;
    Eigen::Vector3d center_of_mass_velocity;
    Eigen::Vector6d base_twist = Eigen::Vector6d::Zero();
    robot_model_->getCOM(center_of_mass);
    robot_model_->getCOMVelocity(center_of_mass_velocity);
    robot_model_->getVelocityTwist(robot_model_->getBaseLinkName(), base_twist);
    center_position.z() += center_of_mass.z() - robot_model_->getBasePoseInWorld().translation().z();
    center_velocity.z() += center_of_mass_velocity.z() - base_twist(2);
  }
  id_prob_->setComReference(center_position, center_velocity);
}

bool ControllerCore::performSafetyChecks()
{

  bool ok = true;

  // Check if we have at least one contact with the ground
  auto contacts = state_estimator_->getContacts();
  bool contact = false;
  auto foot_names = robot_model_->getFootNames();
  for(unsigned int i=0;i<foot_names.size();i++)
    contact = contact || contacts[foot_names[i]];
  if(!contact) // && state_estimator_->getFloatingBasePosition().z() > 0.3 * robot_model_->getStandUpHeight()
    contact_failures_cnt_->increase();
  else
    contact_failures_cnt_->reset();
  if(contact_failures_cnt_->upperLimitReached())
  {
    ok = false;
    PRINT_WARN_NAMED(CLASS_NAME, "Lost estimated contact at all four feet");
  }

  // Check the base orientation
  double roll = robot_model_->getBaseRotationInWorldRPY().x();
  double pitch = robot_model_->getBaseRotationInWorldRPY().y();
  if (roll > M_PI_2 || roll < -M_PI_2) {
    PRINT_WARN_NAMED(CLASS_NAME, "Base roll exceeded the safety limit");
    ok = false;
  }
  if (pitch > M_PI_2 || pitch < -M_PI_2) {
    PRINT_WARN_NAMED(CLASS_NAME, "Base pitch exceeded the safety limit");
    ok = false;
  }

  // Use the existing sustained-overspeed fault path for every actuated limb.
  const auto violations = robot_model_->checkJointVelocities(joint_velocities_);
  for (const auto& limb : robot_model_->getLimbNames()) {
    for (const auto index : robot_model_->getLimbJointsIds(limb)) {
      auto& counter = *velocity_lims_failures_cnt_[index];
      if (violations[index])
        counter.increase();
      else
        counter.reset();
      if (counter.upperLimitReached()) {
        PRINT_WARN_NAMED(CLASS_NAME, "Sustained joint velocity limit violation in " << limb);
        ok = false;
      }
    }
  }

  return ok;
}

void ControllerCore::updateImpedance(const Eigen::VectorXd& des_joint_positions, const Eigen::VectorXd& des_joint_velocities)
{
  impedance_->update();
  des_joint_efforts_impedance_ = impedance_->getKp() * (des_joint_positions - joint_positions_) + impedance_->getKd() * ( des_joint_velocities - joint_velocities_);
}

bool ControllerCore::updateSolver(const Eigen::VectorXd& des_joint_positions)
{
  // Rotate the friction cones based on the terrain orientation
  id_prob_->setFrictionConesR(terrain_estimator_->getTerrainOrientationWorld().transpose());

  // Update the postural
  //impedance_->startInertiaCompensation(true);
  impedance_->update();
  id_prob_->setPosture(impedance_->getKp(),impedance_->getKd(),des_joint_positions);
  //impedance_->startInertiaCompensation(false);

  // Give arm limit projection the measured speeds, before filtering for task feedback.
  inverse_dynamics_applied_ = id_prob_->solve(des_joint_efforts_solver_, period_, joint_velocities_);
  return inverse_dynamics_applied_;
}

void ControllerCore::update(const double& dt)
{
  period_ = dt;
  arm_joints_clear_of_stops_.store(id_prob_->armJointsClearOfStops(joint_positions_));

  // Reset control values
  inverse_dynamics_applied_ = false;
  des_joint_efforts_impedance_.fill(0.0);
  des_joint_efforts_solver_.fill(0.0);
  des_joint_efforts_.fill(0.0);

  // Filter the qdot
  joint_velocities_filt_ = qdot_filter_.process(joint_velocities_);

  // Filter the imu gyroscope and accelerometer
  imu_gyroscope_filt_ = imu_gyroscope_filter_.process(imu_gyroscope_);
  imu_accelerometer_filt_ = imu_accelerometer_filter_.process(imu_accelerometer_);

  // Update state estimator
  updateStateEstimator(period_);

  // Update terrain estimator
  updateTerrainEstimator(period_);

  // Update state machine
  updateStateMachine(period_);

  // Desired joint efforts
  des_joint_efforts_ = des_joint_efforts_solver_ + des_joint_efforts_impedance_;

  // Saturate desired joint efforts
  robot_model_->clampJointEfforts(des_joint_efforts_);

  // Publish the current mode in controller status.
  mode_string_ = getModeAsString();
}

const std::string &ControllerCore::getRobotName()
{
  return robot_name_;
}

const std::vector<std::string>& ControllerCore::getJointNames()
{
  return joint_names_;
}

void ControllerCore::setBaseLinearVelocityCmdX(const double &v)
{
  vel_x_ = v;
  foot_holds_planner_->setBaseLinearVelocityCmdX(vel_x_);
}

void ControllerCore::setBaseLinearVelocityCmdY(const double &v)
{
  vel_y_ = v;
  foot_holds_planner_->setBaseLinearVelocityCmdY(vel_y_);
}

void ControllerCore::setBaseLinearVelocityCmdZ(const double &v)
{
  vel_z_ = v;
  foot_holds_planner_->setBaseLinearVelocityCmdZ(vel_z_);
}

void ControllerCore::setBaseAngularVelocityCmdRoll(const double &v)
{
  vel_roll_ = v;
  foot_holds_planner_->setBaseAngularVelocityCmdRoll(vel_roll_);
}

void ControllerCore::setBaseAngularVelocityCmdPitch(const double &v)
{
  vel_pitch_ = v;
  foot_holds_planner_->setBaseAngularVelocityCmdPitch(vel_pitch_);
}

void ControllerCore::setBaseAngularVelocityCmdYaw(const double &v)
{
  vel_yaw_ = v;
  foot_holds_planner_->setBaseAngularVelocityCmdYaw(vel_yaw_);
}

double ControllerCore::getBaseLinearVelocityCmdX()
{
  return vel_x_;
}

double ControllerCore::getBaseLinearVelocityCmdY()
{
  return vel_y_;
}

double ControllerCore::getBaseLinearVelocityCmdZ()
{
  return vel_z_;
}

double ControllerCore::getBaseAngularVelocityCmdRoll()
{
  return vel_roll_;
}

double ControllerCore::getBaseAngularVelocityCmdPitch()
{
  return vel_pitch_;
}

double ControllerCore::getBaseAngularVelocityCmdYaw()
{
  return vel_yaw_;
}

IDProblem* ControllerCore::getIDProblem() const
{
  return id_prob_.get();
}

bool ControllerCore::appliedInverseDynamics() const
{
  return inverse_dynamics_applied_;
}

GaitGenerator* ControllerCore::getGaitGenerator() const
{
  return gait_generator_.get();
}

StateEstimator* ControllerCore::getStateEstimator() const
{
  return state_estimator_.get();
}

FootholdsPlanner* ControllerCore::getFootholdsPlanner() const
{
  return foot_holds_planner_.get();
}

TerrainEstimator* ControllerCore::getTerrainEstimator() const
{
  return terrain_estimator_.get();
}

Impedance* ControllerCore::getImpedance() const
{
  return impedance_.get();
}

wolf_wbid::QuadrupedRobot* ControllerCore::getRobotModel() const
{
  return robot_model_.get();
}

StateMachine* ControllerCore::getStateMachine() const
{
  return state_machine_.get();
}

std::vector<Eigen::Vector6d>& ControllerCore::getDesiredContactForces()
{
  if(id_prob_)
    des_contact_forces_ = id_prob_->getContactWrenches();
  return des_contact_forces_;
}

std::vector<bool>& ControllerCore::getDesiredContactStates()
{
  auto foot_names = robot_model_->getFootNames();
  for(unsigned int i=0; i<foot_names.size(); i++)
    des_contact_states_[i] = current_mode_ == EXT && id_prob_
        ? id_prob_->isContactEnabled(foot_names[i])
        : gait_generator_->isInStance(foot_names[i]) ||
          gait_generator_->isSeekingTouchdown(foot_names[i]);
  //auto ee_names = robot_model_->getEndEffectorNames();
  //for(unsigned int i=foot_names.size(); i<ee_names.size()+foot_names.size(); i++)
  //  des_contact_states_[i] = false;
  return des_contact_states_;
}

const Eigen::VectorXd &ControllerCore::getDesiredJointEfforts() const
{
  return des_joint_efforts_;
}

std::string ControllerCore::getModeAsString()
{
  return enumToString(current_mode_);
}

std::vector<std::string> ControllerCore::getModesAsString()
{
  return {"WPG", "EXT"};
}

} //namespace
