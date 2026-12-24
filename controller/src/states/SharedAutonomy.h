#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <mc_tasks/LookAtTask.h>

#include <Eigen/Geometry>

struct SharedAutonomy : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  bool sharedAutonomyDataReady(mc_control::fsm::Controller & ctl);
  void fallbackToManualRetargetting(mc_control::fsm::Controller & ctl);
  void addExperimentLogs(mc_control::fsm::Controller & ctl);
  void updateAssistanceMetrics(mc_control::fsm::Controller & ctl,
                               bool active,
                               bool translationActive,
                               bool orientationActive,
                               double effectiveAlpha);

  /// @{ CONFIG
  bool enabled_ = true;
  bool useExperimentAssistanceGate_ = false;
  bool experimentGateOpen_ = false;
  // Single-target blending (default): the assistance is a rate-limited position offset
  // alpha * (goal - operator target) added to the operator's own hand target, so the hand
  // keeps one task and the arm never jumps when alpha or the goal changes.
  // false = legacy dual weighted QP tasks.
  bool singleTargetBlending_ = true;
  double assistOffsetMaxSpeed_ = 0.3; // [m/s]
  Eigen::Vector3d assistOffset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d humanTargetPosition_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d blendedTargetPosition_ = Eigen::Vector3d::Zero();
  // The operator target is read from the hand task. If no other state rewrote the task
  // since this state last wrote the blended target, reuse the remembered operator target
  // instead of treating the blended one as operator input (which would accumulate).
  sva::PTransformd humanTarget_ = sva::PTransformd::Identity();
  sva::PTransformd lastHumanTarget_ = sva::PTransformd::Identity();
  sva::PTransformd lastWrittenTarget_ = sva::PTransformd::Identity();
  bool lastWrittenValid_ = false;
  // Human-readable assistance state for the GUI/log; every change is logged so that a
  // condition with assistance never silently runs as manual teleoperation.
  std::string assistanceStatus_ = "starting";
  void setAssistanceStatus(const std::string & status, bool problem);
  void readHumanTarget(mc_control::fsm::Controller & ctl);
  void applyAssistOffset(mc_control::fsm::Controller & ctl,
                         const Eigen::Vector3d & desiredOffset,
                         const Eigen::Quaterniond & desiredRotation);
  // Shadow mode (single-target blending only): the assistance is computed with the same
  // dynamics and logged as computed-offset, but the robot's applied offset stays at zero.
  //  - apply_assistance=false: shadow even in conditions with assistance (first robot trials).
  //  - shadow_when_assistance_off=true: conditions without assistance still log what the
  //    assistance would have done, for offline comparison.
  // Grasp offset added to the goal position, per goal name and hand [m, robot world frame].
  // Defaults reproduce the previously hard-coded MuJoCo kitchen values; the YAML key
  // goal_offsets replaces the whole table when present.
  struct GoalOffset
  {
    Eigen::Vector3d right = Eigen::Vector3d::Zero();
    Eigen::Vector3d left = Eigen::Vector3d::Zero();
  };
  std::unordered_map<std::string, GoalOffset> goalOffsets_ = {
      {"grab_potato1", {Eigen::Vector3d(-0.02, -0.02, 0.0), Eigen::Vector3d(-0.02, 0.0, 0.0)}},
      {"grab_bottle", {Eigen::Vector3d(-0.03, 0.02, 0.0), Eigen::Vector3d(-0.03, -0.02, 0.0)}},
      {"grab_pitcher", {Eigen::Vector3d(-0.10, 0.0, 0.0), Eigen::Vector3d(-0.10, 0.0, 0.0)}},
      {"grab_salt", {Eigen::Vector3d(-0.03, -0.02, 0.0), Eigen::Vector3d(-0.03, 0.0, 0.0)}},
      {"grab_sauce", {Eigen::Vector3d(-0.03, -0.02, 0.0), Eigen::Vector3d(-0.03, -0.02, 0.0)}}};
  // Virtual hand: the point the assistance pulls towards the goal, fixed in the hand
  // control frame (RHPS1: the wrist support plate). p = c + R * virtualHandOffset_, with c
  // the plate position and R its world orientation. Zero = the plate itself.
  Eigen::Vector3d virtualHandOffset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d virtualHandPoint(const sva::PTransformd & X) const;
  Eigen::Vector3d humanVirtualHand_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d blendedVirtualHand_ = Eigen::Vector3d::Zero();
  // Orientation assistance (single-target mode): rotate the hand about the virtual hand so
  // that the hand axis (local, RHPS1 gripper: -Z) points from p to the goal, i.e. plate
  // centre, virtual hand and goal on one line. The full correction is the minimal rotation
  // from the current axis to the goal direction, limited to max_angle, scaled by alpha
  // (slerp) and rate-limited. Inside freeze_distance the direction to the goal is not
  // recomputed (it becomes ill-defined close to the goal); the last correction is kept.
  bool orientationAssist_ = false;
  Eigen::Vector3d orientationHandAxis_ = Eigen::Vector3d(0.0, 0.0, -1.0);
  double orientationMaxSpeed_ = 0.5; // [rad/s]
  double orientationMaxAngle_ = 0.7854; // [rad]
  double orientationFreezeDistance_ = 0.10; // [m]
  Eigen::Quaterniond assistRotation_ = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond computedRotation_ = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond fullRotation_ = Eigen::Quaterniond::Identity();
  bool fullRotationValid_ = false;
  bool orientationFrozen_ = false;
  std::string fullRotationGoal_;
  // Between-trial reset (written by ViveHandBridge): clears the per-trial assistance memory.
  std::string experimentResetKey_ = "ANA::Experiment::reset_count";
  int lastExperimentResetCount_ = -1;
  void clearTrialState(mc_control::fsm::Controller & ctl);
  double assistAngle_ = 0.0;
  double computedAngle_ = 0.0;
  Eigen::Quaterniond desiredAssistRotation(const Eigen::Vector3d & goal, double alpha);
  bool applyAssistance_ = true;
  bool shadowWhenAssistanceOff_ = true;
  bool shadow_ = false;
  Eigen::Vector3d computedOffset_ = Eigen::Vector3d::Zero();
  void commandAssist(mc_control::fsm::Controller & ctl,
                     const Eigen::Vector3d & desiredOffset,
                     const Eigen::Quaterniond & desiredRotation = Eigen::Quaterniond::Identity());
  std::string experimentAssistanceKey_ = "ANA::Experiment::assistance_enabled";
  bool warnedMissingData_ = false;
  double alpha;
  int currentGoal;
  Eigen::Vector3d targetPosition;
  Eigen::Vector3d targetOrientationDown;
  Eigen::Quaternion<double> targetOrientation;
  std::vector<double> targetPositions;
  std::vector<double> targetOrientations;
  double limitDistanceOrientation = -10.00;
  double limitDistanceTranslation = -10.00;
  std::unordered_map<int, std::vector<double>> mapOfGoalPositions;
  std::unordered_map<int, std::vector<double>> mapOfGoalOrientations;
  std::string handToChoose;
  std::vector<std::string> activeJoints_; // If empty use all joints
  Eigen::Vector6d dimWeight_ = Eigen::Vector6d::Ones();
  Eigen::Vector6d dimStiffness_ = Eigen::Vector6d::Ones();
  std::string overwritten_Task;
  std::string arm_Task;
  std::string target_frame_;
  sva::PTransformd X_body_frame = sva::PTransformd::Identity();
  mc_rbdyn::FramePtr frame_;
  mc_rtc::Configuration config_;
  /// @}

  /// @{ State
  std::shared_ptr<mc_tasks::TransformTask> hand_taskTranslation;
  std::shared_ptr<mc_tasks::LookAtTask> hand_taskOrientation;
  std::shared_ptr<mc_tasks::VectorOrientationTask> hand_taskOrientationDown;
  double stiffness_ = 2.0;
  double weight_ = 0.0;
  double stiffnessOrientationTask_ = 2.0;
  double weightOrientationTask = 0.0;

  /// @{ 共享自主实验日志
  bool dataReady_ = false;
  bool selectedForAssistance_ = false;
  bool assistanceRequested_ = false;
  bool assistanceActive_ = false;
  bool translationAssistanceActive_ = false;
  bool orientationAssistanceActive_ = false;
  bool previousAssistanceActive_ = false;
  double effectiveAlpha_ = 0.0;
  double targetDistance_ = 0.0;
  double cumulativeActiveDuration_ = 0.0;
  double currentEpisodeDuration_ = 0.0;
  unsigned int activeEpisodeCount_ = 0;
  std::string currentGoalNameLog_ = "none";
  /// @}
  /// @}

};
