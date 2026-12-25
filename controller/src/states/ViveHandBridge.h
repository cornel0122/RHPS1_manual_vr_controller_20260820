#pragma once

#include <mc_control/fsm/State.h>
#include <mc_control/generic_gripper.h>
#include <mc_tasks/ForceConstrainedTransformTask.h>
#include <mc_tasks/PostureTask.h>
#include <mc_tasks/TransformTask.h>
#include <limits>
#include <geometry_msgs/msg/accel_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <vr_interface_msgs/msg/controller.hpp>
#include <vr_interface_msgs/msg/tracker.hpp>
#include <rclcpp/rclcpp.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <vector>

struct ViveHandBridge : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  using Controller = vr_interface_msgs::msg::Controller;
  using Tracker = vr_interface_msgs::msg::Tracker;

  template<typename MsgT>
  struct TimedSample
  {
    double time = 0.0;
    MsgT msg;
  };

  struct HandState
  {
    struct VelocityDiagnostics
    {
      Eigen::Vector3d targetPositionWorld = Eigen::Vector3d::Zero();
      Eigen::Vector3d linearWorld = Eigen::Vector3d::Zero();
      Eigen::Vector3d angularWorld = Eigen::Vector3d::Zero();
      Eigen::Vector3d linearCommandWorldRequested = Eigen::Vector3d::Zero();
      Eigen::Vector3d angularCommandWorldRequested = Eigen::Vector3d::Zero();
      Eigen::Vector3d linearCommandLocal = Eigen::Vector3d::Zero();
      Eigen::Vector3d angularCommandLocal = Eigen::Vector3d::Zero();
      Eigen::Vector3d linearCommandWorldTaskFrame = Eigen::Vector3d::Zero();
      Eigen::Vector3d angularCommandWorldTaskFrame = Eigen::Vector3d::Zero();
      double linearDirectionCosine = 0.0;
      double linearMagnitudeRatio = 0.0;
      double angularDirectionCosine = 0.0;
      double angularMagnitudeRatio = 0.0;
      bool sampleValid = false;
      bool linearComparisonValid = false;
      bool angularComparisonValid = false;
    };

    std::string serial;
    std::string topic;
    rclcpp::Subscription<Controller>::SharedPtr sub;
    Controller latest;
    std::deque<TimedSample<Controller>> history;
    double latestSampleTime = 0.0;
    bool hasData = false;
    bool zeroed = false;
    // Input safety: receive time of the newest pose-valid sample, receive time of the
    // newest message of any validity (buttons stay usable while the pose is invalid),
    // whether the target is currently frozen as stale, and how many control cycles
    // had their target speed-limited.
    double lastValidReceiveTime = -1.0;
    double lastRawReceiveTime = -1.0;
    bool inputStale = false;
    uint64_t rateLimitedCycles = 0;
    // Target this bridge commanded last cycle. RelativeRetargetting writes its own
    // (stale) target into the same task every cycle before this bridge runs, so
    // task->target() must not be used as "the previous command".
    sva::PTransformd lastCommand = sva::PTransformd::Identity();
    bool lastCommandValid = false;
    bool rawResetButton = false;
    bool previousReceivedResetButton = false;
    bool resetPressPending = false;
    uint64_t resetPressCount = 0;
    double resetPressTime = -1.0;
    bool previousResetButton = false;
    bool previousGripperButton = false;
    bool previousGraspNotificationButton = false;
    bool gripperReady = false;
    bool gripperClosed = false;
    bool graspConfirmed = false;
    bool gripperCommandActive = false;
    bool analogOpeningInitialized = false;
    double analogOpening = 0.0;
    // Ring trigger path (right LEAP hand only): filtered trigger progress in [0, 1]
    // and the rate-limited 16-joint command that is sent to the gripper.
    bool ringProgressInitialized = false;
    double ringProgress = 0.0;
    std::vector<double> ringCommandQ;
    // Sake2 contact hold: when the encoder stays behind the command on the open side and has
    // stopped moving, the object blocks the fingers. The target is then kept just past the
    // contact instead of following the trigger inwards (the Dynamixel otherwise stalls at its
    // torque limit until its overload protection cuts the torque).
    bool contactHold = false;
    double contactHoldQ = 0.0;
    // Last contact-hold state reported on the grasp event topic.
    bool contactHoldReported = false;
    double contactLagTime = 0.0;
    // Sake2 opening (same scale as the trigger target: 0 closed, 1 open) of the interpolated command and
    // of the encoder; NaN until known.
    double contactCommandOpening = std::numeric_limits<double>::quiet_NaN();
    double contactMeasuredOpening = std::numeric_limits<double>::quiet_NaN();
    int gripperEncoderIndex = -2; // -2 unresolved, -1 unavailable
    bool gripperRangeResolved = false;
    double gripperCloseQ = std::numeric_limits<double>::quiet_NaN();
    double gripperOpenQ = std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d zeroVive = Eigen::Vector3d::Zero();
    Eigen::Matrix3d zeroRotation = Eigen::Matrix3d::Identity();
    sva::PTransformd zeroRobot = sva::PTransformd::Identity();
    sva::PTransformd previousTarget = sva::PTransformd::Identity();
    double previousTargetTime = 0.0;
    bool previousTargetValid = false;
    sva::MotionVecd heldTargetVelocity = sva::MotionVecd::Zero();
    VelocityDiagnostics velocityDiagnostics;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr legacyPosePub;
    rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr legacyVelocityPub;
    std::shared_ptr<mc_tasks::ForceConstrainedTransformTask> task;
  };

  struct TrackerState
  {
    std::string serial;
    std::string topic;
    rclcpp::Subscription<Tracker>::SharedPtr sub;
    Tracker latest;
    std::deque<TimedSample<Tracker>> history;
    double latestSampleTime = 0.0;
    bool hasData = false;
    bool zeroed = false;
    double lastValidReceiveTime = -1.0;
    bool inputStale = false;
    uint64_t rateLimitedCycles = 0;
    sva::PTransformd lastCommand = sva::PTransformd::Identity();
    bool lastCommandValid = false;
    Eigen::Vector3d zeroPosition = Eigen::Vector3d::Zero();
    Eigen::Matrix3d zeroRotation = Eigen::Matrix3d::Identity();
    sva::PTransformd zeroRobot = sva::PTransformd::Identity();
    sva::PTransformd previousTarget = sva::PTransformd::Identity();
    double previousTargetTime = 0.0;
    bool previousTargetValid = false;
    sva::MotionVecd heldTargetVelocity = sva::MotionVecd::Zero();
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr legacyPosePub;
    rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr legacyVelocityPub;
    std::shared_ptr<mc_tasks::TransformTask> task;
  };

  void onController(HandState & hand, const Controller::SharedPtr msg);
  void updateRawButtons(HandState & hand, const Controller & msg);
  HandState * routeController(const std::string & topic, const Controller & msg);
  bool inputIsStale(double lastValidReceiveTime) const;
  bool rawButtonsFresh(const HandState & hand) const;
  sva::PTransformd rateLimitTarget(const sva::PTransformd & current,
                                   const sva::PTransformd & target,
                                   double dt,
                                   uint64_t & limitedCycles) const;
  sva::MotionVecd clampFeedforwardVelocity(const sva::MotionVecd & velocity) const;
  void onTracker(TrackerState & tracker, const Tracker::SharedPtr msg);
  void onAnyController(const std::string & topic, const Controller::SharedPtr msg);
  void onAnyTracker(const std::string & topic, const Tracker::SharedPtr msg);
  void onExperimentCommand(const std_msgs::msg::String::SharedPtr msg);
  void onControlModeCommand(const std_msgs::msg::String::SharedPtr msg);
  void applyPendingExperimentCommand(mc_control::fsm::Controller & ctl);
  void applyPendingControlModeCommand();
  void holdAndRearmTracking();
  void holdCurrentTargets();
  bool startOrResumeTracking(mc_control::fsm::Controller & ctl);
  void pauseTracking();
  void processExperimentReset(mc_control::fsm::Controller & ctl);
  void captureExperimentStartPose(mc_control::fsm::Controller & ctl);
  std::string controlStateName() const;
  void clearInputHistories();
  std::string experimentConditionName(int condition) const;
  struct ExperimentConditionSpec
  {
    int id = 0;
    std::string name;
    // One-way delays [s]; the operator perceives command_delay + video_delay.
    double commandDelay = 0.0;
    double videoDelay = 0.0;
    // none | pre_grasp | pre_and_post_grasp
    std::string assistance = "none";
    // right | both
    std::string hands = "right";
    // none | hmm | chmm: which recogniser output drives the assistance.
    std::string intentModel = "none";
  };
  const ExperimentConditionSpec * findExperimentCondition(int condition) const;
  void loadExperimentConditions(const mc_rtc::Configuration & config, bool legacyConditionsAllowed);
  void publishExperimentState(const std::string & event);
  void onExperimentTrialEvent(const std_msgs::msg::String::SharedPtr msg);
  void requestExperimentReset(const std::string & reason);
  void openGrippersForReset(mc_control::fsm::Controller & ctl);
  // Drops grasp/contact state of one hand; optionally commands the open target.
  void releaseHandGripper(mc_control::fsm::Controller & ctl,
                          HandState & hand,
                          const std::string & gripperName,
                          const std::string & side,
                          bool commandOpen);
  bool gripperRestartAvailable() const;
  void pressGripperRestart(const std::string & side);
  void processGripperRestart(mc_control::fsm::Controller & ctl);
  void pollGripperRestartStatus(mc_control::fsm::Controller & ctl);
  std::string gripperRestartHelperLabel() const;
  std::string openingPairLabel(const HandState & hand) const;
  std::string gripperHoldingLabel(const HandState & hand) const;
  void updateDelayedInputs();
  double now() const;
  void pushSample(HandState & state, const Controller & msg);
  void pushSample(TrackerState & state, const Tracker & msg);
  template<typename StateT>
  void selectDelayedSample(StateT & state);
  Eigen::Vector3d vivePosition(const Controller & msg) const;
  Eigen::Matrix3d viveRotation(const Controller & msg) const;
  Eigen::Vector3d controllerHandOffset(const HandState & hand) const;
  Eigen::Vector3d trackerPosition(const Tracker & msg) const;
  Eigen::Matrix3d trackerRotation(const Tracker & msg) const;
  Eigen::Vector3d relativeHandPosition(const HandState & hand) const;
  Eigen::Matrix3d relativeHandRotation(const HandState & hand) const;
  Eigen::Matrix3d relativeTrackerRotation(const TrackerState & tracker) const;
  Eigen::Vector3d mapDeltaToRobot(const Eigen::Vector3d & delta, bool leftHand, bool applyMaxStep = true) const;
  Eigen::Vector3d mapWaistRelativePositionToRobot(const Eigen::Vector3d & position, bool leftHand) const;
  Eigen::Matrix3d rpyDegreesToMatrix(const Eigen::Vector3d & rpyDegrees) const;
  Eigen::Vector3d rotationVectorFromMatrix(const Eigen::Matrix3d & rotation) const;
  Eigen::Matrix3d matrixFromRotationVector(const Eigen::Vector3d & rotationVector) const;
  Eigen::Matrix3d mapHandRotationDeltaToRobot(const Eigen::Matrix3d & delta,
                                              const Eigen::Matrix3d & sideCorrection,
                                              bool leftHand) const;
  Eigen::Matrix3d mapArmRotationDeltaToRobot(const Eigen::Matrix3d & delta) const;
  sva::PTransformd blendFromTrackingHold(const sva::PTransformd & held, const sva::PTransformd & target) const;
  void setZero(mc_control::fsm::Controller & ctl);
  void updateHand(mc_control::fsm::Controller & ctl, HandState & hand);
  void updateArm(mc_control::fsm::Controller & ctl, TrackerState & tracker);
  sva::MotionVecd computeTargetVelocity(sva::PTransformd & previousTarget,
                                         double & previousTargetTime,
                                         bool & previousTargetValid,
                                         sva::MotionVecd & heldTargetVelocity,
                                         const sva::PTransformd & target,
                                         double sampleTime,
                                         HandState::VelocityDiagnostics * diagnostics = nullptr);
  void updateVelocityDiagnostics(HandState & hand,
                                 const sva::PTransformd & target,
                                 const sva::MotionVecd & worldVelocity,
                                 const sva::MotionVecd & commandWorldVelocity);
  void setupVelocityValidation(mc_control::fsm::Controller & ctl);
  void addVelocityValidationLogs(mc_control::fsm::Controller & ctl, HandState & hand, const std::string & side);
  sva::MotionVecd feedforwardVelocity(const sva::MotionVecd & velocity) const;
  void publishLegacyPoseVelocity(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & posePub,
                                 const rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr & velocityPub,
                                 const sva::PTransformd & target,
                                 const sva::MotionVecd & velocity);
  void processHardwareTestRequests(mc_control::fsm::Controller & ctl);
  void updateHardwareTestGripper(mc_control::fsm::Controller & ctl);
  void disarmHardwareTest(const std::string & reason);
  bool initializeLeapHandTuning(mc_control::fsm::Controller & ctl);
  void addLeapHandTuningGui(mc_control::fsm::Controller & ctl);
  void addLeapHandTuningLogs(mc_control::fsm::Controller & ctl);
  void setLeapQuickEndpoint(size_t group, bool high);
  void applyLeapQuickInterpolation(size_t group, double percent);
  std::string leapGroupPoseSummary(size_t group, bool high) const;
  std::string leapSequenceStageLabel() const;
  void recordHardwareTestEvent(const std::string & event);
  void processRightArmTestRequests(mc_control::fsm::Controller & ctl);
  void updateRightArmTest(mc_control::fsm::Controller & ctl);
  void disarmRightArmTest(mc_control::fsm::Controller & ctl, const std::string & reason);
  bool initializeRightArmTuning(mc_control::fsm::Controller & ctl);
  void addRightArmTuningGui(mc_control::fsm::Controller & ctl);
  void addRightArmTuningLogs(mc_control::fsm::Controller & ctl);
  void updateGrippers(mc_control::fsm::Controller & ctl);
  bool sakeContactHoldActive() const;
  // Returns true when it has commanded the gripper itself (contact hold engaged).
  bool updateSakeContactHold(mc_control::fsm::Controller & ctl,
                             HandState & hand,
                             mc_control::Gripper & gripper,
                             double opening,
                             const std::string & side);
  void publishAdhesionCommand();
  void publishGraspEvent(const std::string & hand, const std::string & event, double triggerValue);
  void updateAnalogGraspState(HandState & hand, const std::string & side);
  bool confirmGrasp(HandState & hand, const std::string & side, const std::string & source, bool trustedOverride);
  bool resetPressed(HandState & hand) const;
  bool gripperPressed(HandState & hand) const;
  bool graspNotificationPressed(const HandState & hand) const;
  double analogGripperOpening(HandState & hand);
  double analogTriggerProgress(HandState & hand);
  bool initializeRingPath(mc_control::fsm::Controller & ctl);
  bool ringPathActive() const;
  std::vector<double> ringModelTarget(double progress) const;
  std::vector<double> ringModelToCommand(const std::vector<double> & modelQ) const;
  void updateRingGripper(mc_control::fsm::Controller & ctl, HandState & hand, mc_control::Gripper & gripper);
  std::string ringSegmentLabel(double progress) const;
  void addRingPathGui(mc_control::fsm::Controller & ctl);
  bool leftEnabled() const;
  bool rightEnabled() const;

private:
  std::shared_ptr<rclcpp::Node> node_;
  bool ownsRclcpp_ = false;
  bool zeroRequested_ = false;
  bool autoZero_ = true;
  bool autoZeroDone_ = false;
  bool requireInitialTwoHandReset_ = true;
  bool initialZeroRequiresArmTrackers_ = true;
  std::string activeSide_ = "both";
  bool trackingStarted_ = false;
  bool trackingEverStarted_ = false;
  // A new experiment session un-zeroes the head bridge; the next start asks it for a fresh zero.
  bool headZeroPendingForSession_ = false;
  bool trackingPaused_ = false;
  bool initialLeftResetSeen_ = false;
  bool initialRightResetSeen_ = false;
  bool initialWaitingForDataLogged_ = false;
  // Controller time [s] accumulated from ctl.timeStep. The start/resume handover is
  // timed with it (not the ROS wall clock) so the blend advances evenly every cycle.
  double controlTime_ = 0.0;
  double trackingHandoverStartTime_ = -1.0;
  double trackingHandoverDuration_ = 2.0;
  // Input safety layer (<= 0 disables each item).
  // Freeze a hand/arm target when no pose-valid sample arrived for this long [s].
  double inputStaleTimeout_ = 0.25;
  // Maximum speed at which a hand/arm task target may move [m/s, rad/s].
  double targetMaxLinearSpeed_ = 1.5;
  double targetMaxAngularSpeed_ = 4.0;
  // A cycle counts as "speed-limited" only when the limited target is still this far
  // behind the requested one; smaller gaps are the normal smoothing of ~90 Hz VIVE
  // steps inside the 500 Hz control loop and do not mean the operator was slowed down.
  double rateLimitReportLinear_ = 0.01;
  double rateLimitReportAngular_ = 0.05;
  // Menu state from messages older than this is ignored [s].
  double rawButtonTimeout_ = 0.5;
  // Stiffness of the hand / upper-arm retargeting tasks, re-applied every cycle (<= 0: leave as is).
  // RelativeRetargetting / OrientationRetargetting reset their task to minStiffness (5) every cycle
  // on the VIVE path because they never see their own input as "active"; with 5 the real hand
  // lagged the target by ~0.3 s (2026-11-24 log). The original design ramps up to maxStiffness (50).
  double handTaskStiffness_ = 0.0;
  double armTaskStiffness_ = 0.0;
  void applyTaskStiffness();
  double twoHandPressWindow_ = 0.5;
  double twoHandPauseHoldDuration_ = 1.5;
  double bothMenuHoldStartTime_ = -1.0;
  double bothMenuHoldProgress_ = 0.0;
  bool menuActionArmed_ = true;
  uint64_t startResumeCount_ = 0;
  uint64_t pauseCount_ = 0;

  bool experimentStartPoseCaptured_ = false;
  bool experimentResetRequested_ = false;
  bool experimentResetAbortRequested_ = false;
  bool experimentResetActive_ = false;
  double experimentResetDuration_ = 8.0;
  double experimentResetStartTime_ = -1.0;
  double experimentResetProgress_ = 0.0;
  std::string experimentResetStatus_ = "not requested";
  sva::PTransformd experimentStartLeftHand_ = sva::PTransformd::Identity();
  sva::PTransformd experimentStartRightHand_ = sva::PTransformd::Identity();
  sva::PTransformd experimentStartLeftArm_ = sva::PTransformd::Identity();
  sva::PTransformd experimentStartRightArm_ = sva::PTransformd::Identity();
  sva::PTransformd experimentStartHead_ = sva::PTransformd::Identity();
  sva::PTransformd experimentResetFromLeftHand_ = sva::PTransformd::Identity();
  sva::PTransformd experimentResetFromRightHand_ = sva::PTransformd::Identity();
  sva::PTransformd experimentResetFromLeftArm_ = sva::PTransformd::Identity();
  sva::PTransformd experimentResetFromRightArm_ = sva::PTransformd::Identity();
  sva::PTransformd experimentResetFromHead_ = sva::PTransformd::Identity();
  std::vector<std::vector<double>> experimentStartPosture_;
  std::vector<std::vector<double>> experimentResetFromPosture_;
  // Reset path: lift the hand/arm targets to the higher of the current and start heights first,
  // then move horizontally to the start pose. Fraction of the reset spent lifting (0 if no lift).
  double experimentResetLiftFraction_ = 0.35;
  double experimentResetActiveLiftFraction_ = 0.0;
  double experimentResetActiveDuration_ = 8.0;
  // A reset whose targets are already this close to the start pose finishes in experiment_reset_short_duration.
  double experimentResetNearTranslation_ = 0.01;
  double experimentResetNearRotationDeg_ = 3.0;
  double experimentResetShortDuration_ = 0.5;
  bool experimentResetOpensGrippers_ = true;
  // Running tracking is paused instead of rejecting the reset.
  bool experimentResetPausesTracking_ = true;
  // A new condition holds the robot, starts a reset and withdraws the start permission.
  bool experimentResetOnCondition_ = false;
  // A condition received while tracking is RUNNING is dropped instead of interrupting the trial.
  bool experimentRejectConditionWhileRunning_ = false;
  std::string experimentResetReason_ = "";
  int experimentResetCount_ = 0;
  // Start permission: the participant's menu chord starts tracking only after the experimenter ticks it.
  bool experimentStartRequiresPermission_ = false;
  bool experimentStartPermitted_ = false;
  bool experimentStartBlockedLogged_ = false;
  std::string experimentStartStatus_ = "";
  // Sake2 single-hand driver restart: RViz writes a request file, a helper on the same PC
  // (control_pc/gripper_restart_helper.py) restarts that driver and writes a status file.
  bool gripperRestartEnabled_ = true;
  std::string gripperRestartRequestFile_ = "/tmp/ana_gripper_restart_request.json";
  std::string gripperRestartStatusFile_ = "/tmp/ana_gripper_restart_status.json";
  double gripperRestartConfirmWindow_ = 5.0;
  double gripperRestartCooldown_ = 5.0;
  double gripperRestartAnswerTimeout_ = 5.0;
  double gripperRestartPollPeriod_ = 0.5;
  std::string gripperRestartArmedSide_ = "";
  double gripperRestartArmedTime_ = -1.0;
  std::string gripperRestartPendingSide_ = "";
  int gripperRestartSeq_ = 0;
  std::string gripperRestartRunId_ = "";
  std::string gripperRestartLastId_ = "";
  std::string gripperRestartLastSide_ = "";
  double gripperRestartLastRequestTime_ = -1.0e9;
  double gripperRestartLastPoll_ = -1.0e9;
  bool gripperRestartAnswered_ = true;
  std::string gripperRestartLastState_ = "";
  std::string gripperRestartStatus_ = "no request yet";
  double gripperRestartHelperTime_ = 0.0;
  std::string gripperRestartHelperMode_ = "";

  HandState left_;
  HandState right_;
  TrackerState leftArm_;
  TrackerState rightArm_;
  TrackerState waist_;
  std::vector<rclcpp::Subscription<Controller>::SharedPtr> controllerSubs_;
  std::vector<rclcpp::Subscription<Tracker>::SharedPtr> trackerSubs_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr adhesionPub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr graspEventPub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experimentCommandSub_;
  // Acknowledgement of the applied condition, so the Operator PC console can confirm a switch.
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr experimentAckPub_;
  // JSON snapshot of the condition, reset counter and start permission (transient_local).
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr experimentStatePub_;
  std::string experimentStateTopic_ = "/ana/experiment_state";
  // Trial events from the Operator PC console, copied into the controller log.
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experimentTrialSub_;
  std::string experimentTrialTopic_ = "/ana/experiment_trial_event";
  int experimentTrialNumber_ = 0;
  bool experimentTrialActive_ = false;
  std::string experimentTrialParticipant_ = "";
  std::string experimentTrialTarget_ = "";
  std::string experimentTrialOutcome_ = "";
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr controlModeSub_;

  std::string leftTaskName_ = "ANA::LeftHandRetargetingTask";
  std::string rightTaskName_ = "ANA::RightHandRetargetingTask";
  std::string leftArmTaskName_ = "ANA::LeftArmRetargetingTask";
  std::string rightArmTaskName_ = "ANA::RightArmRetargetingTask";
  std::string headTaskName_ = "ANA::HeadRetargetingTask";
  std::string leftGripper_ = "l_gripper";
  std::string rightGripper_ = "r_gripper";
  std::string leftGripperJoint_ = "L_HAND_THUMB_J0";
  std::string rightGripperJoint_ = "R_HAND_THUMB_J0";
  std::string gripperProfile_ = "generic";
  unsigned int expectedGripperActiveJoints_ = 0;
  std::string robotWaistFrame_ = "BODY";
  std::string leftRobotHandFrame_ = "LeftHand";
  std::string rightRobotHandFrame_ = "RightHand";
  mc_rtc::Configuration config_;
  std::shared_ptr<mc_tasks::TransformTask> headTask_;
  std::shared_ptr<mc_tasks::PostureTask> rightShoulderOverrideTask_;

  double scale_ = 1.0;
  Eigen::Vector3d axisScale_ = Eigen::Vector3d::Ones();
  Eigen::Vector3d waistReferenceOffsetBody_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d handPositionOffsetBody_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d leftControllerHandOffset_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d rightControllerHandOffset_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d waistToRobotPosition_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d neutralBodyFromWaist_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d leftHandNeutralCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d rightHandNeutralCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d leftArmNeutralCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d rightArmNeutralCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d directHandOrientationAxisFix_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d directHandRotationSignFix_ = Eigen::Vector3d::Ones();
  int directHandRotationAxisMode_ = 0;
  Eigen::Matrix3d leftHandOrientationCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d rightHandOrientationCorrection_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d leftHandOrientationOffsetRpyDeg_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d rightHandOrientationOffsetRpyDeg_ = Eigen::Vector3d::Zero();
  double maxStep_ = 0.35;
  double directWaistMaxDistance_ = 1.2;
  double inputDelay_ = 0.0;
  bool experimentConditionEnabled_ = false;
  bool experimentConditionRequired_ = false;
  bool experimentRearmOnCommand_ = true;
  bool experimentConditionReceived_ = false;
  bool experimentAssistanceEnabled_ = false;
  bool pendingExperimentCommand_ = false;
  int experimentCondition_ = 0;
  int pendingExperimentCondition_ = 0;
  double experimentDelayedInputSeconds_ = 1.5;
  std::string experimentCommandTopic_ = "/ana/experiment_condition";
  std::string experimentAckTopic_ = "/ana/experiment_condition_ack";
  std::string controlModeTopic_ = "/ana/vive_control_mode";
  std::string pendingControlMode_ = "both";
  bool pendingControlModeCommand_ = false;
  std::string experimentSessionId_ = "none";
  std::string pendingExperimentSessionId_ = "none";
  std::string experimentConditionName_ = "not configured";
  std::string experimentConditionKey_ = "ANA::Experiment::condition";
  std::string experimentConditionNameKey_ = "ANA::Experiment::condition_name";
  std::string experimentSessionKey_ = "ANA::Experiment::session_id";
  std::string experimentAssistanceKey_ = "ANA::Experiment::assistance_enabled";
  std::string experimentDelayKey_ = "ANA::Experiment::input_delay";
  std::string experimentConditionReadyKey_ = "ANA::Experiment::condition_received";
  std::string experimentAssistanceLeftKey_ = "ANA::Experiment::assistance_left_enabled";
  std::string experimentAssistanceRightKey_ = "ANA::Experiment::assistance_right_enabled";
  std::string experimentAssistanceScopeKey_ = "ANA::Experiment::assistance_scope";
  std::string experimentIntentModelKey_ = "ANA::Experiment::intent_model";
  std::string experimentVideoDelayKey_ = "ANA::Experiment::video_delay";
  std::string experimentResetCountKey_ = "ANA::Experiment::reset_count";
  std::vector<ExperimentConditionSpec> experimentConditions_;
  std::string experimentAssistanceScope_ = "none";
  std::string experimentAssistanceHands_ = "right";
  std::string experimentIntentModel_ = "none";
  double experimentVideoDelay_ = 0.0;
  double openValue_ = 0.7;
  double closedValue_ = 0.05;
  double gripperSafetyThresholdDeg_ = 8.0;
  int gripperSafetyIterations_ = 8;
  double gripperSafetyReleaseDeg_ = 0.0;
  double gripperSafetyVmaxPercent_ = 0.05;
  bool sakeContactHoldEnabled_ = true;
  double sakeContactHoldCommandMaxOpening_ = 0.118;
  double sakeContactHoldMeasuredMinOpening_ = 0.115;
  double sakeContactHoldLagTime_ = 1.5;
  double sakeContactHoldSqueezeDeg_ = 3.0;
  double sakeContactHoldReleaseHysteresis_ = 0.05;
  double adhesionOpenValue_ = 0.0;
  double adhesionClosedValue_ = 0.01;
  std::string gripperControlMode_ = "toggle_grip";
  std::string graspNotificationInput_ = "trigger";
  double graspNotificationTriggerThreshold_ = 0.9;
  double analogTriggerDeadzone_ = 0.05;
  double analogTriggerFilterAlpha_ = 0.2;
  double analogGripperClosedThreshold_ = 0.9;
  double analogGripperOpenedThreshold_ = 0.1;
  double velocityFeedforwardGain_ = 1.0;
  double linearVelocityGain_ = 1.0;
  double angularVelocityGain_ = 1.0;
  double velocityValidationArrowScale_ = 0.5;
  double velocityValidationMinSpeed_ = 0.01;
  double velocityFilterAlpha_ = 0.7;
  double velocitySampleTimeout_ = 0.1;
  bool leftPositionHorizontalFix_ = true;
  int leftPositionHorizontalMode_ = 2;
  bool debugHandMapping_ = false;
  double debugHandMappingInterval_ = 1.0;
  double lastHandMappingDebugTime_ = 0.0;
  bool controlGrippers_ = true;
  bool gripperSafetyEnabled_ = false;
  bool controlMujocoAdhesion_ = true;
  bool controlHandOrientation_ = true;
  bool handOrientationCalibrationGui_ = false;
  bool useVelocityFeedforward_ = true;
  bool useLinearVelocityFeedforward_ = true;
  bool useAngularVelocityFeedforward_ = false;
  bool velocityValidation_ = false;
  bool publishLegacyUnityTopics_ = true;
  bool neutralBodyCalibration_ = false;
  bool wristPivotCompensation_ = false;
  bool directWaistKeepHandSide_ = true;
  bool invertHandOrientationDelta_ = true;
  bool invertArmOrientationDelta_ = false;
  Eigen::Vector3d armRotationSignFix_ = Eigen::Vector3d::Ones();
  Eigen::Vector3d armAngularVelocitySignFix_ = Eigen::Vector3d::Ones();
  int leftHandRotationAxisMode_ = 0;
  int rightHandRotationAxisMode_ = 1;
  bool useWaistReference_ = true;
  bool directWaistControl_ = true;
  std::string adhesionTopic_ = "/ana/mujoco/adhesion";
  std::string graspEventTopic_ = "/rtgr/operator/grasp_events";
  uint64_t graspEventSequence_ = 0;
  bool guiLeftGraspNotificationRequested_ = false;
  bool guiRightGraspNotificationRequested_ = false;
  uint64_t leftGraspNotificationCount_ = 0;
  uint64_t rightGraspNotificationCount_ = 0;
  std::string lastGraspNotificationStatus_ = "none";
  bool hardwareTestAvailable_ = false;
  bool hardwareTestArmed_ = false;
  bool hardwareTestCommandActive_ = false;
  bool hardwareTestDisarmRequested_ = false;
  bool hardwareTestApplyRequested_ = false;
  bool hardwareTestHoldRequested_ = false;
  bool hardwareTestCaptureRequested_ = false;
  bool hardwareTestRestoreRequested_ = false;
  bool hardwareTestApplying_ = false;
  std::string hardwareTestArmRequest_;
  std::string hardwareTestSide_ = "none";
  std::string hardwareTestStatus_ = "unavailable";
  std::string hardwareTestLastEvent_ = "none";
  uint64_t hardwareTestEventSequence_ = 0;
  double hardwareTestApplyDuration_ = 5.0;
  double hardwareTestApplyStartTime_ = -1.0;
  double hardwareTestApplyProgress_ = 0.0;
  std::vector<std::string> leapJointNames_;
  std::vector<double> leapJointMinimum_;
  std::vector<double> leapJointMaximum_;
  // NOTE: despite the name this is Gripper::curPosition(), i.e. the gripper's *commanded* position.
  std::vector<double> leapActualQ_;
  // Gripper::actualQ, filled by mc_rtc from the robot encoders (NaN when the robot provides none).
  std::vector<double> leapEncoderQ_;
  bool leapEncoderAvailable_ = false;
  std::vector<int> leapEncoderIndex_; // index of each LEAP joint in refJointOrder (-1: not found)
  std::vector<double> leapEditorQ_;
  std::vector<double> leapCapturedQ_;
  std::vector<double> leapCommandQ_;
  std::vector<double> leapApplyFromQ_;
  std::vector<double> leapApplyToQ_;
  std::array<std::vector<double>, 4> leapQuickLowQ_;
  std::array<std::vector<double>, 4> leapQuickHighQ_;
  std::array<double, 4> leapQuickPercent_ = {0.0, 0.0, 0.0, 0.0};
  std::array<std::vector<double>, 4> leapCandidateQ_;
  std::array<bool, 4> leapCandidateValid_ = {false, false, false, false};
  // Saved candidate as a YAML list in degrees (slot order), shown in RViz and logged, so poses taught on the
  // real hand can be pasted into leap_ring (operator_pc/tools/leap_ring_calibration.py from-poses).
  std::array<std::string, 4> leapCandidateText_;
  int leapCandidateSaveRequest_ = -1;
  int leapCandidateLoadRequest_ = -1;
  bool leapBuiltinCandidatesLoadRequested_ = false;
  std::string leapActiveCandidate_ = "none";
  bool leapSequenceStartRequested_ = false;
  bool leapSequenceActive_ = false;
  size_t leapSequenceStage_ = 0;
  double leapSequenceStageStartTime_ = -1.0;
  std::array<double, 4> leapSequenceStageDurations_ = {5.0, 4.0, 4.0, 4.0};
  double leapBuiltinThumbClosureScale_ = 1.0;
  std::vector<double> leapSequenceFromQ_;
  std::vector<double> leapSequenceToQ_;

  // Right-hand trigger closure path: "linear" keeps the whole-hand opening mapping,
  // "ring" follows the A->B->C->D keyframes (thumb and index close a loop).
  // Keyframes are in model/URDF convention; command = sign * model + offset.
  std::string leapTriggerPath_ = "linear";
  bool ringConfigValid_ = false;
  bool ringDirectionVerified_ = false;
  bool ringAvailable_ = false;
  std::string ringStatus_ = "not configured (leap_ring missing)";
  std::array<std::vector<double>, 4> ringKeyframesModel_;
  std::array<double, 4> ringBreakpoints_ = {0.0, 0.30, 0.65, 1.0};
  double ringMaxSpeed_ = 1.5707963267948966; // rad/s (90 deg/s)
  // Hardware slot i receives sign[i] * model[map[i]] + offset[i] (map = identity by default).
  // On RHPS1 the LEAP plugin sends the joints in model chain order, while the LEAP motor numbering is
  // side-swing first, so the MCP_k / PIP_k slots are swapped (2026-11-24 joint test + URDF check).
  std::vector<size_t> ringJointMap_ = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
  std::vector<double> ringJointSign_;
  std::vector<double> ringJointOffset_;
  std::vector<double> ringJointMinimum_;
  std::vector<double> ringJointMaximum_;
  bool leapRingCandidatesLoadRequested_ = false;

  bool rightArmTestAvailable_ = false;
  bool rightArmTestArmed_ = false;
  bool rightArmTestCommandActive_ = false;
  bool rightArmTestArmRequested_ = false;
  bool rightArmTestDisarmRequested_ = false;
  bool rightArmTestApplyRequested_ = false;
  bool rightArmTestHoldRequested_ = false;
  bool rightArmTestCaptureRequested_ = false;
  bool rightArmTestRestoreRequested_ = false;
  bool rightArmTestLoadDefaultRequested_ = false;
  bool rightArmTestApplying_ = false;
  std::string rightArmTestStatus_ = "unavailable";
  double rightArmTestApplyDuration_ = 8.0;
  double rightArmTestApplyStartTime_ = -1.0;
  double rightArmTestApplyProgress_ = 0.0;
  double rightHandTaskWeightBeforeTest_ = 0.0;
  double rightArmTaskWeightBeforeTest_ = 0.0;
  double rightShoulderOverrideWeightBeforeTest_ = 0.0;
  std::vector<std::string> rightArmJointNames_;
  std::vector<double> rightArmJointMinimum_;
  std::vector<double> rightArmJointMaximum_;
  std::vector<double> rightArmActualQ_;
  std::vector<double> rightArmEditorQ_;
  std::vector<double> rightArmCapturedQ_;
  std::vector<double> rightArmCommandQ_;
  std::vector<double> rightArmApplyFromQ_;
  std::vector<double> rightArmApplyToQ_;
  std::vector<double> rightArmDefaultPose_;
  std::vector<std::string> velocityValidationLogEntries_;
};
