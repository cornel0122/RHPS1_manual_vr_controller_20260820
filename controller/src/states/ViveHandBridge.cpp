#include "ViveHandBridge.h"

#include <mc_control/fsm/Controller.h>
#include <mc_rtc/constants.h>
#include <mc_rtc/gui.h>
#include <mc_rtc/gui/Arrow.h>
#include <mc_rtc/logging.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <limits>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>

void ViveHandBridge::configure(const mc_rtc::Configuration & config)
{
  config_.load(config);
  config("left_serial", left_.serial);
  config("right_serial", right_.serial);
  config("left_topic", left_.topic);
  config("right_topic", right_.topic);
  config("left_arm_serial", leftArm_.serial);
  config("right_arm_serial", rightArm_.serial);
  config("waist_serial", waist_.serial);
  config("left_arm_topic", leftArm_.topic);
  config("right_arm_topic", rightArm_.topic);
  config("waist_topic", waist_.topic);
  config("left_task", leftTaskName_);
  config("right_task", rightTaskName_);
  config("left_arm_task", leftArmTaskName_);
  config("right_arm_task", rightArmTaskName_);
  config("head_task", headTaskName_);
  config("scale", scale_);
  if(config.has("axis_scale"))
  {
    axisScale_ = config("axis_scale");
  }
  if(config.has("hand_position_offset_body"))
  {
    handPositionOffsetBody_ = config("hand_position_offset_body");
  }
  if(config.has("waist_reference_offset_body"))
  {
    waistReferenceOffsetBody_ = config("waist_reference_offset_body");
  }
  if(config.has("waist_to_robot_position_forward"))
  {
    const Eigen::Vector3d row = config("waist_to_robot_position_forward");
    waistToRobotPosition_.row(0) = row.transpose();
  }
  if(config.has("waist_to_robot_position_left"))
  {
    const Eigen::Vector3d row = config("waist_to_robot_position_left");
    waistToRobotPosition_.row(1) = row.transpose();
  }
  if(config.has("waist_to_robot_position_up"))
  {
    const Eigen::Vector3d row = config("waist_to_robot_position_up");
    waistToRobotPosition_.row(2) = row.transpose();
  }
  config("neutral_body_calibration", neutralBodyCalibration_);
  auto loadMatrixRows = [&config](const std::string & prefix, Eigen::Matrix3d & matrix) {
    const char * suffixes[3] = {"_x", "_y", "_z"};
    for(int rowIndex = 0; rowIndex < 3; ++rowIndex)
    {
      const std::string key = prefix + suffixes[rowIndex];
      if(config.has(key))
      {
        const Eigen::Vector3d row = config(key);
        matrix.row(rowIndex) = row.transpose();
      }
    }
  };
  loadMatrixRows("neutral_body_from_waist", neutralBodyFromWaist_);
  loadMatrixRows("left_hand_neutral_correction", leftHandNeutralCorrection_);
  loadMatrixRows("right_hand_neutral_correction", rightHandNeutralCorrection_);
  loadMatrixRows("left_arm_neutral_correction", leftArmNeutralCorrection_);
  loadMatrixRows("right_arm_neutral_correction", rightArmNeutralCorrection_);
  if(config.has("direct_hand_orientation_axis_fix_x"))
  {
    const Eigen::Vector3d row = config("direct_hand_orientation_axis_fix_x");
    directHandOrientationAxisFix_.row(0) = row.transpose();
  }
  if(config.has("direct_hand_orientation_axis_fix_y"))
  {
    const Eigen::Vector3d row = config("direct_hand_orientation_axis_fix_y");
    directHandOrientationAxisFix_.row(1) = row.transpose();
  }
  if(config.has("direct_hand_orientation_axis_fix_z"))
  {
    const Eigen::Vector3d row = config("direct_hand_orientation_axis_fix_z");
    directHandOrientationAxisFix_.row(2) = row.transpose();
  }
  if(config.has("direct_hand_rotation_sign_fix"))
  {
    directHandRotationSignFix_ = config("direct_hand_rotation_sign_fix");
  }
  config("direct_hand_rotation_axis_mode", directHandRotationAxisMode_);
  if(config.has("left_controller_hand_offset"))
  {
    leftControllerHandOffset_ = config("left_controller_hand_offset");
  }
  if(config.has("right_controller_hand_offset"))
  {
    rightControllerHandOffset_ = config("right_controller_hand_offset");
  }
  config("wrist_pivot_compensation", wristPivotCompensation_);
  config("left_position_horizontal_fix", leftPositionHorizontalFix_);
  config("left_position_horizontal_mode", leftPositionHorizontalMode_);
  config("debug_hand_mapping", debugHandMapping_);
  config("debug_hand_mapping_interval", debugHandMappingInterval_);
  if(config.has("left_hand_orientation_offset_rpy_deg"))
  {
    leftHandOrientationOffsetRpyDeg_ = config("left_hand_orientation_offset_rpy_deg");
    leftHandOrientationCorrection_ = rpyDegreesToMatrix(leftHandOrientationOffsetRpyDeg_);
  }
  if(config.has("right_hand_orientation_offset_rpy_deg"))
  {
    rightHandOrientationOffsetRpyDeg_ = config("right_hand_orientation_offset_rpy_deg");
    rightHandOrientationCorrection_ = rpyDegreesToMatrix(rightHandOrientationOffsetRpyDeg_);
  }
  config("hand_orientation_calibration_gui", handOrientationCalibrationGui_);
  config("max_step", maxStep_);
  config("direct_waist_max_distance", directWaistMaxDistance_);
  config("input_delay", inputDelay_);
  config("experiment_condition_enabled", experimentConditionEnabled_);
  config("experiment_condition_required", experimentConditionRequired_);
  config("experiment_rearm_on_command", experimentRearmOnCommand_);
  config("experiment_condition_topic", experimentCommandTopic_);
  config("experiment_condition_ack_topic", experimentAckTopic_);
  config("control_mode_topic", controlModeTopic_);
  config("experiment_delayed_input_seconds", experimentDelayedInputSeconds_);
  experimentDelayedInputSeconds_ = std::max(0.0, experimentDelayedInputSeconds_);
  config("experiment_state_topic", experimentStateTopic_);
  config("experiment_trial_topic", experimentTrialTopic_);
  config("experiment_reset_on_condition", experimentResetOnCondition_);
  config("experiment_reject_condition_while_running", experimentRejectConditionWhileRunning_);
  config("experiment_reset_opens_grippers", experimentResetOpensGrippers_);
  config("experiment_reset_pauses_tracking", experimentResetPausesTracking_);
  config("experiment_reset_lift_fraction", experimentResetLiftFraction_);
  experimentResetLiftFraction_ = std::clamp(experimentResetLiftFraction_, 0.0, 0.8);
  config("experiment_reset_near_translation", experimentResetNearTranslation_);
  config("experiment_reset_near_rotation_deg", experimentResetNearRotationDeg_);
  config("experiment_reset_short_duration", experimentResetShortDuration_);
  experimentResetShortDuration_ = std::max(0.1, experimentResetShortDuration_);
  config("experiment_start_requires_permission", experimentStartRequiresPermission_);
  config("gripper_restart_enabled", gripperRestartEnabled_);
  config("gripper_restart_request_file", gripperRestartRequestFile_);
  config("gripper_restart_status_file", gripperRestartStatusFile_);
  config("gripper_restart_confirm_window", gripperRestartConfirmWindow_);
  config("gripper_restart_cooldown", gripperRestartCooldown_);
  config("gripper_restart_answer_timeout", gripperRestartAnswerTimeout_);
  loadExperimentConditions(config, false);
  config("auto_zero", autoZero_);
  config("require_initial_two_hand_reset", requireInitialTwoHandReset_);
  config("initial_zero_requires_arm_trackers", initialZeroRequiresArmTrackers_);
  config("active_side", activeSide_);
  std::transform(activeSide_.begin(), activeSide_.end(), activeSide_.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if(activeSide_ != "both" && activeSide_ != "left" && activeSide_ != "right")
  {
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[{}] Invalid active_side '{}'; expected both, left or right", name(), activeSide_);
  }
  config("control_grippers", controlGrippers_);
  config("control_mujoco_adhesion", controlMujocoAdhesion_);
  config("control_hand_orientation", controlHandOrientation_);
  config("invert_hand_orientation_delta", invertHandOrientationDelta_);
  config("invert_arm_orientation_delta", invertArmOrientationDelta_);
  if(config.has("arm_rotation_sign_fix")) { armRotationSignFix_ = config("arm_rotation_sign_fix"); }
  if(config.has("arm_angular_velocity_sign_fix"))
  {
    armAngularVelocitySignFix_ = config("arm_angular_velocity_sign_fix");
  }
  config("left_hand_rotation_axis_mode", leftHandRotationAxisMode_);
  config("right_hand_rotation_axis_mode", rightHandRotationAxisMode_);
  config("use_waist_reference", useWaistReference_);
  config("direct_waist_control", directWaistControl_);
  config("robot_waist_frame", robotWaistFrame_);
  config("direct_waist_keep_hand_side", directWaistKeepHandSide_);
  config("tracking_handover_duration", trackingHandoverDuration_);
  config("two_hand_press_window", twoHandPressWindow_);
  config("two_hand_pause_hold_duration", twoHandPauseHoldDuration_);
  config("experiment_reset_duration", experimentResetDuration_);
  experimentResetDuration_ = std::max(0.5, experimentResetDuration_);
  config("leap_tuning_apply_duration", hardwareTestApplyDuration_);
  std::vector<double> leapSequenceStageDurations(leapSequenceStageDurations_.begin(),
                                                 leapSequenceStageDurations_.end());
  config("leap_abcd_stage_durations", leapSequenceStageDurations);
  if(leapSequenceStageDurations.size() == leapSequenceStageDurations_.size())
  {
    for(size_t i = 0; i < leapSequenceStageDurations_.size(); ++i)
    {
      leapSequenceStageDurations_[i] = std::clamp(leapSequenceStageDurations[i], 1.0, 15.0);
    }
  }
  else
  {
    mc_rtc::log::warning("[{}] leap_abcd_stage_durations must contain four values; using defaults", name());
  }
  config("leap_builtin_thumb_closure_scale", leapBuiltinThumbClosureScale_);
  leapBuiltinThumbClosureScale_ = std::clamp(leapBuiltinThumbClosureScale_, 0.0, 1.0);

  // Ring trigger path for the right LEAP hand. Any invalid entry keeps the linear path.
  config("leap_trigger_path", leapTriggerPath_);
  if(leapTriggerPath_ != "linear" && leapTriggerPath_ != "ring")
  {
    mc_rtc::log::warning("[{}] unknown leap_trigger_path '{}'; using linear", name(), leapTriggerPath_);
    leapTriggerPath_ = "linear";
  }
  // mc_rtc calls configure() once per configuration layer (base states, the derived
  // state, Parallel sub-state configs), and most layers do not contain leap_ring.
  // Only a layer that actually provides leap_ring may change the ring configuration;
  // otherwise a later layer would silently discard a valid one.
  if(config.has("leap_ring"))
  {
    ringConfigValid_ = false;
    const auto ring = config("leap_ring");
    constexpr size_t leapJointCount = 16;
    std::string problem;
    const std::array<std::string, 4> labels = {"A", "B", "C", "D"};
    for(size_t k = 0; k < labels.size() && problem.empty(); ++k)
    {
      std::vector<double> keyframeDeg;
      ring(labels[k], keyframeDeg);
      if(keyframeDeg.size() != leapJointCount)
      {
        problem = "keyframe " + labels[k] + " must contain 16 values";
        break;
      }
      ringKeyframesModel_[k].clear();
      for(const double value : keyframeDeg) { ringKeyframesModel_[k].push_back(mc_rtc::constants::toRad(value)); }
    }
    std::vector<double> breakpoints(ringBreakpoints_.begin(), ringBreakpoints_.end());
    ring("breakpoints", breakpoints);
    if(problem.empty())
    {
      if(breakpoints.size() != 4 || breakpoints.front() != 0.0 || breakpoints.back() != 1.0
         || !(breakpoints[0] < breakpoints[1] && breakpoints[1] < breakpoints[2] && breakpoints[2] < breakpoints[3]))
      {
        problem = "breakpoints must be four increasing values from 0 to 1";
      }
      else
      {
        std::copy(breakpoints.begin(), breakpoints.end(), ringBreakpoints_.begin());
      }
    }
    double maxSpeedDeg = mc_rtc::constants::toDeg(ringMaxSpeed_);
    ring("max_speed_deg_s", maxSpeedDeg);
    ringMaxSpeed_ = mc_rtc::constants::toRad(std::clamp(maxSpeedDeg, 5.0, 180.0));
    std::vector<double> sign(leapJointCount, 1.0);
    std::vector<double> offsetDeg(leapJointCount, 0.0);
    std::vector<int> jointMap(leapJointCount);
    for(size_t i = 0; i < leapJointCount; ++i) { jointMap[i] = static_cast<int>(i); }
    ring("joint_map", jointMap);
    ring("joint_sign", sign);
    ring("joint_offset_deg", offsetDeg);
    ring("direction_verified", ringDirectionVerified_);
    if(problem.empty() && (sign.size() != leapJointCount || offsetDeg.size() != leapJointCount))
    {
      problem = "joint_sign and joint_offset_deg must contain 16 values";
    }
    if(problem.empty())
    {
      for(const double s : sign)
      {
        if(s != 1.0 && s != -1.0) { problem = "joint_sign entries must be +1 or -1"; }
      }
    }
    if(problem.empty())
    {
      // joint_map must be a permutation of 0..15: every model joint drives exactly one slot.
      std::vector<int> sorted = jointMap;
      std::sort(sorted.begin(), sorted.end());
      for(size_t i = 0; i < leapJointCount && problem.empty(); ++i)
      {
        if(sorted.size() != leapJointCount || sorted[i] != static_cast<int>(i))
        {
          problem = "joint_map must be a permutation of 0..15";
        }
      }
    }
    if(problem.empty())
    {
      ringJointMap_.assign(jointMap.begin(), jointMap.end());
      ringJointSign_ = sign;
      ringJointOffset_.clear();
      for(const double value : offsetDeg) { ringJointOffset_.push_back(mc_rtc::constants::toRad(value)); }
      ringConfigValid_ = true;
      ringStatus_ = "configured";
    }
    else
    {
      ringStatus_ = "invalid leap_ring: " + problem;
      mc_rtc::log::error("[{}] {}; the right trigger keeps the linear path", name(), ringStatus_);
    }
  }
  // Whether a requested ring path can actually be used is decided in start(),
  // after every configuration layer has been applied.
  config("right_arm_tuning_apply_duration", rightArmTestApplyDuration_);
  std::vector<double> rightArmDefaultPoseDeg = {-30.0, -20.0, 5.0, -120.0, -20.0, 0.0, 20.0};
  config("right_arm_tuning_pose_deg", rightArmDefaultPoseDeg);
  rightArmDefaultPose_.clear();
  rightArmDefaultPose_.reserve(rightArmDefaultPoseDeg.size());
  for(const double value : rightArmDefaultPoseDeg) { rightArmDefaultPose_.push_back(mc_rtc::constants::toRad(value)); }
  twoHandPressWindow_ = std::max(0.05, twoHandPressWindow_);
  twoHandPauseHoldDuration_ = std::max(0.5, twoHandPauseHoldDuration_);
  experimentResetDuration_ = std::max(1.0, experimentResetDuration_);
  hardwareTestApplyDuration_ = std::max(1.0, hardwareTestApplyDuration_);
  rightArmTestApplyDuration_ = std::max(1.0, rightArmTestApplyDuration_);
  config("adhesion_topic", adhesionTopic_);
  config("grasp_event_topic", graspEventTopic_);
  config("gripper_control_mode", gripperControlMode_);
  config("grasp_notification_input", graspNotificationInput_);
  if(gripperControlMode_ != "toggle_grip" && gripperControlMode_ != "analog_trigger")
  {
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[{}] Invalid gripper_control_mode '{}'; expected toggle_grip or analog_trigger", name(), gripperControlMode_);
  }
  if(graspNotificationInput_ != "trigger" && graspNotificationInput_ != "grip")
  {
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[{}] Invalid grasp_notification_input '{}'; expected trigger or grip", name(), graspNotificationInput_);
  }
  if(config.has("grasp_notification_trigger_threshold"))
  {
    config("grasp_notification_trigger_threshold", graspNotificationTriggerThreshold_);
  }
  else
  {
    // 兼容旧配置名，但该阈值现在只用于 trigger 通知，不再控制夹具。
    config("gripper_trigger_threshold", graspNotificationTriggerThreshold_);
  }
  config("analog_trigger_deadzone", analogTriggerDeadzone_);
  config("analog_trigger_filter_alpha", analogTriggerFilterAlpha_);
  config("analog_gripper_closed_threshold", analogGripperClosedThreshold_);
  config("analog_gripper_opened_threshold", analogGripperOpenedThreshold_);
  analogTriggerDeadzone_ = std::clamp(analogTriggerDeadzone_, 0.0, 0.49);
  analogTriggerFilterAlpha_ = std::clamp(analogTriggerFilterAlpha_, 0.0, 1.0);
  analogGripperClosedThreshold_ = std::clamp(analogGripperClosedThreshold_, 0.0, 1.0);
  analogGripperOpenedThreshold_ = std::clamp(analogGripperOpenedThreshold_, 0.0, 1.0);
  if(analogGripperOpenedThreshold_ >= analogGripperClosedThreshold_)
  {
    mc_rtc::log::error_and_throw<std::runtime_error>(
        "[{}] analog_gripper_opened_threshold ({:.3f}) must be smaller than "
        "analog_gripper_closed_threshold ({:.3f})",
        name(), analogGripperOpenedThreshold_, analogGripperClosedThreshold_);
  }
  config("use_velocity_feedforward", useVelocityFeedforward_);
  config("velocity_feedforward_gain", velocityFeedforwardGain_);
  useLinearVelocityFeedforward_ = useVelocityFeedforward_;
  linearVelocityGain_ = velocityFeedforwardGain_;
  config("use_linear_velocity_feedforward", useLinearVelocityFeedforward_);
  config("use_angular_velocity_feedforward", useAngularVelocityFeedforward_);
  config("linear_velocity_gain", linearVelocityGain_);
  config("angular_velocity_gain", angularVelocityGain_);
  config("velocity_filter_alpha", velocityFilterAlpha_);
  config("velocity_sample_timeout", velocitySampleTimeout_);
  velocityFilterAlpha_ = std::clamp(velocityFilterAlpha_, 0.0, 1.0);
  velocitySampleTimeout_ = std::max(0.0, velocitySampleTimeout_);
  config("input_stale_timeout", inputStaleTimeout_);
  config("target_max_linear_speed", targetMaxLinearSpeed_);
  config("target_max_angular_speed", targetMaxAngularSpeed_);
  config("raw_button_timeout", rawButtonTimeout_);
  config("hand_task_stiffness", handTaskStiffness_);
  config("arm_task_stiffness", armTaskStiffness_);
  mc_rtc::log::info("[{}] input safety: stale timeout {:.2f} s, target speed limit {:.2f} m/s / {:.2f} rad/s, "
                    "handover {:.2f} s (<= 0 disables)",
                    name(), inputStaleTimeout_, targetMaxLinearSpeed_, targetMaxAngularSpeed_,
                    trackingHandoverDuration_);
  config("velocity_validation", velocityValidation_);
  config("velocity_validation_arrow_scale", velocityValidationArrowScale_);
  config("velocity_validation_min_speed", velocityValidationMinSpeed_);
  config("publish_legacy_unity_topics", publishLegacyUnityTopics_);
  config("left_gripper", leftGripper_);
  config("right_gripper", rightGripper_);
  config("left_gripper_joint", leftGripperJoint_);
  config("right_gripper_joint", rightGripperJoint_);
  config("gripper_profile", gripperProfile_);
  config("gripper_expected_active_joints", expectedGripperActiveJoints_);
  config("left_robot_hand_frame", leftRobotHandFrame_);
  config("right_robot_hand_frame", rightRobotHandFrame_);
  config("open_value", openValue_);
  config("closed_value", closedValue_);
  config("gripper_safety_enabled", gripperSafetyEnabled_);
  if(config.has("gripper_safety"))
  {
    const auto safety = config("gripper_safety");
    safety("threshold", gripperSafetyThresholdDeg_);
    safety("iter", gripperSafetyIterations_);
    safety("release", gripperSafetyReleaseDeg_);
    safety("vmaxPercent", gripperSafetyVmaxPercent_);
  }
  gripperSafetyIterations_ = std::max(1, gripperSafetyIterations_);
  gripperSafetyVmaxPercent_ = std::clamp(gripperSafetyVmaxPercent_, 0.0, 1.0);
  if(config.has("sake_contact_hold"))
  {
    const auto hold = config("sake_contact_hold");
    hold("enabled", sakeContactHoldEnabled_);
    hold("command_max_opening", sakeContactHoldCommandMaxOpening_);
    hold("measured_min_opening", sakeContactHoldMeasuredMinOpening_);
    hold("lag_time", sakeContactHoldLagTime_);
    hold("squeeze_deg", sakeContactHoldSqueezeDeg_);
    hold("release_hysteresis", sakeContactHoldReleaseHysteresis_);
  }
  sakeContactHoldCommandMaxOpening_ = std::clamp(sakeContactHoldCommandMaxOpening_, 0.0, 1.0);
  sakeContactHoldMeasuredMinOpening_ = std::clamp(sakeContactHoldMeasuredMinOpening_, 0.0, 1.0);
  sakeContactHoldLagTime_ = std::max(0.0, sakeContactHoldLagTime_);
  sakeContactHoldSqueezeDeg_ = std::max(0.0, sakeContactHoldSqueezeDeg_);
  sakeContactHoldReleaseHysteresis_ = std::clamp(sakeContactHoldReleaseHysteresis_, 0.0, 0.5);
  config("adhesion_open_value", adhesionOpenValue_);
  config("adhesion_closed_value", adhesionClosedValue_);
}

void ViveHandBridge::start(mc_control::fsm::Controller & ctl)
{
  // 共享自主通过这个只读状态判断 Vive 是否已经完成双手确认并开始控制。
  ctl.datastore().make_call(name() + "::tracking_started", [this]() -> bool { return trackingStarted_; });
  ctl.datastore().make_call("ANA::Vive::tracking_started", [this]() -> bool { return trackingStarted_; });
  ctl.datastore().make_call("ANA::Vive::control_mode", [this]() -> std::string { return activeSide_; });

  loadExperimentConditions(mc_rtc::Configuration{}, true);
  if(experimentConditionEnabled_)
  {
    ctl.datastore().make<int>(experimentConditionKey_, experimentCondition_);
    ctl.datastore().make<std::string>(experimentConditionNameKey_, experimentConditionName_);
    ctl.datastore().make<std::string>(experimentSessionKey_, experimentSessionId_);
    ctl.datastore().make<bool>(experimentAssistanceKey_, false);
    ctl.datastore().make<double>(experimentDelayKey_, inputDelay_);
    ctl.datastore().make<bool>(experimentConditionReadyKey_, false);
    ctl.datastore().make<bool>(experimentAssistanceLeftKey_, false);
    ctl.datastore().make<bool>(experimentAssistanceRightKey_, false);
    ctl.datastore().make<std::string>(experimentAssistanceScopeKey_, experimentAssistanceScope_);
    ctl.datastore().make<std::string>(experimentIntentModelKey_, experimentIntentModel_);
    ctl.datastore().make<double>(experimentVideoDelayKey_, experimentVideoDelay_);
    // Without permission gating every start is allowed, as before.
    experimentStartPermitted_ = !experimentStartRequiresPermission_;
    experimentStartStatus_ = experimentStartPermitted_ ? "allowed" : "blocked: tick 'Participant may start'";
  }
  else
  {
    experimentStartRequiresPermission_ = false;
    experimentStartPermitted_ = true;
  }
  // SharedAutonomy / IntentRecognitionBridge clear their per-trial state when this counter changes.
  ctl.datastore().make<int>(experimentResetCountKey_, experimentResetCount_);

  // 机器人相关的 frame、夹具和人体相对偏移在启动时按当前 RobotModule 覆盖。
  // 这样 HRP4CR 与 RHPS1 可以共用 Vive 设备校准，同时保留各自的机器人参数。
  if(config_.has("robot") && config_("robot").has(ctl.robot().name()))
  {
    const auto robotConfig = config_("robot")(ctl.robot().name());
    robotConfig("robot_waist_frame", robotWaistFrame_);
    robotConfig("left_robot_hand_frame", leftRobotHandFrame_);
    robotConfig("right_robot_hand_frame", rightRobotHandFrame_);
    robotConfig("left_gripper", leftGripper_);
    robotConfig("right_gripper", rightGripper_);
    robotConfig("left_gripper_joint", leftGripperJoint_);
    robotConfig("right_gripper_joint", rightGripperJoint_);
    robotConfig("waist_reference_offset_body", waistReferenceOffsetBody_);
    robotConfig("hand_position_offset_body", handPositionOffsetBody_);
    robotConfig("control_mujoco_adhesion", controlMujocoAdhesion_);
    robotConfig("open_value", openValue_);
    robotConfig("closed_value", closedValue_);
  }

  if(controlGrippers_)
  {
    auto prepareGripper = [&](HandState & hand, const std::string & gripperName, const std::string & configuredJoint,
                              const std::string & side)
    {
      hand.gripperReady = false;
      if(!ctl.robot().hasGripper(gripperName))
      {
        mc_rtc::log::error("[{}] {} gripper '{}' is not registered; Vive grip commands are disabled",
                           name(), side, gripperName);
        return;
      }
      auto & gripper = ctl.robot().gripper(gripperName);
      if(gripper.activeJoints().empty())
      {
        mc_rtc::log::error(
            "[{}] {} gripper '{}' has no active joints; Vive grip commands cannot move it",
            name(), side, gripperName);
        return;
      }
      if(expectedGripperActiveJoints_ > 0
         && gripper.activeJoints().size() != static_cast<size_t>(expectedGripperActiveJoints_))
      {
        mc_rtc::log::error(
            "[{}] {} gripper '{}' profile '{}' expects {} active joint(s), but RobotModule registered {}; "
            "Vive grip commands are disabled",
            name(), side, gripperName, gripperProfile_, expectedGripperActiveJoints_, gripper.activeJoints().size());
      }
      else
      {
        if(!gripper.hasActiveJoint(configuredJoint))
        {
          mc_rtc::log::info(
              "[{}] {} gripper '{}' does not contain legacy joint '{}'; whole-gripper commands will control "
              "all {} RobotModule active joints",
              name(), side, gripperName, configuredJoint, gripper.activeJoints().size());
        }
        if(gripperSafetyEnabled_)
        {
          gripper.actualCommandDiffTrigger(mc_rtc::constants::toRad(gripperSafetyThresholdDeg_));
          gripper.overCommandLimitIterN(static_cast<unsigned int>(gripperSafetyIterations_));
          gripper.releaseSafetyOffset(mc_rtc::constants::toRad(gripperSafetyReleaseDeg_));
          gripper.percentVMAX(gripperSafetyVmaxPercent_);
          mc_rtc::log::info("[{}] {} gripper safety: threshold={:.1f}deg, iter={}, release={:.1f}deg, vmax={:.1f}%",
                            name(), side, gripperSafetyThresholdDeg_, gripperSafetyIterations_,
                            gripperSafetyReleaseDeg_, 100.0 * gripperSafetyVmaxPercent_);
        }
        hand.gripperReady = true;
        mc_rtc::log::success(
            "[{}] {} gripper '{}' ready: profile={}, active_joints={}, control_mode={}, notification_input={}", name(),
            side, gripperName, gripperProfile_, gripper.activeJoints().size(), gripperControlMode_,
            graspNotificationInput_);
      }
    };
    if(leftEnabled()) { prepareGripper(left_, leftGripper_, leftGripperJoint_, "left"); }
    if(rightEnabled()) { prepareGripper(right_, rightGripper_, rightGripperJoint_, "right"); }
    if(sakeContactHoldActive())
    {
      mc_rtc::log::info("[{}] Sake2 contact hold: command opening <= {:.3f} and measured opening >= {:.3f} for "
                        "{:.2f}s, squeeze={:.1f}deg",
                        name(), sakeContactHoldCommandMaxOpening_, sakeContactHoldMeasuredMinOpening_,
                        sakeContactHoldLagTime_, sakeContactHoldSqueezeDeg_);
      ctl.logger().addLogEntry(name() + "_left_contact_hold", this, [this]() { return left_.contactHold; });
      ctl.logger().addLogEntry(name() + "_right_contact_hold", this, [this]() { return right_.contactHold; });
      ctl.logger().addLogEntry(name() + "_left_gripper_command_opening", this,
                               [this]() { return left_.contactCommandOpening; });
      ctl.logger().addLogEntry(name() + "_left_gripper_measured_opening", this,
                               [this]() { return left_.contactMeasuredOpening; });
      ctl.logger().addLogEntry(name() + "_right_gripper_command_opening", this,
                               [this]() { return right_.contactCommandOpening; });
      ctl.logger().addLogEntry(name() + "_right_gripper_measured_opening", this,
                               [this]() { return right_.contactMeasuredOpening; });
      ctl.gui()->addElement(
          this, {"Avatar", "Vive", "Grasp detection (Sake2)"},
          mc_rtc::gui::Label("Rule",
                             []() {
                               return std::string("held = command opening <= max AND measured opening >= min, "
                                                  "for the hold time");
                             }),
          mc_rtc::gui::Label("Left command / measured opening",
                             [this]() { return openingPairLabel(left_); }),
          mc_rtc::gui::Label("Right command / measured opening",
                             [this]() { return openingPairLabel(right_); }),
          mc_rtc::gui::Label("Left", [this]() { return gripperHoldingLabel(left_); }),
          mc_rtc::gui::Label("Right", [this]() { return gripperHoldingLabel(right_); }),
          mc_rtc::gui::NumberInput(
              "Command opening max (0-1)", [this]() { return sakeContactHoldCommandMaxOpening_; },
              [this](double v) { sakeContactHoldCommandMaxOpening_ = std::clamp(v, 0.0, 1.0); }),
          mc_rtc::gui::NumberInput(
              "Measured opening min (0-1)", [this]() { return sakeContactHoldMeasuredMinOpening_; },
              [this](double v) { sakeContactHoldMeasuredMinOpening_ = std::clamp(v, 0.0, 1.0); }),
          mc_rtc::gui::NumberInput("Hold time [s]", [this]() { return sakeContactHoldLagTime_; },
                                   [this](double v) { sakeContactHoldLagTime_ = std::max(0.0, v); }));
    }
  }

  // The RViz-only tuning tools are deliberately limited to the physical LEAP
  // manual controller. They bypass Vive tracking, but still go through the
  // mc_rtc gripper, posture task and LEAPHandPlugin safety/transport path.
  hardwareTestAvailable_ = controlGrippers_ && gripperProfile_ == "leap" && !experimentConditionEnabled_;
  hardwareTestArmed_ = false;
  hardwareTestCommandActive_ = false;
  hardwareTestDisarmRequested_ = false;
  hardwareTestApplyRequested_ = false;
  hardwareTestHoldRequested_ = false;
  hardwareTestCaptureRequested_ = false;
  hardwareTestRestoreRequested_ = false;
  leapBuiltinCandidatesLoadRequested_ = false;
  hardwareTestApplying_ = false;
  leapSequenceStartRequested_ = false;
  leapSequenceActive_ = false;
  leapSequenceStage_ = 0;
  hardwareTestArmRequest_.clear();
  hardwareTestSide_ = "none";
  hardwareTestApplyProgress_ = 0.0;
  hardwareTestStatus_ = hardwareTestAvailable_ ? "DISARMED - arm the right hand editor to begin" : "unavailable";
  hardwareTestLastEvent_ = "controller state started";
  hardwareTestEventSequence_ = 0;

  rightArmTestAvailable_ = hardwareTestAvailable_;
  rightArmTestArmed_ = false;
  rightArmTestCommandActive_ = false;
  rightArmTestArmRequested_ = false;
  rightArmTestDisarmRequested_ = false;
  rightArmTestApplyRequested_ = false;
  rightArmTestHoldRequested_ = false;
  rightArmTestCaptureRequested_ = false;
  rightArmTestRestoreRequested_ = false;
  rightArmTestLoadDefaultRequested_ = false;
  rightArmTestApplying_ = false;
  rightArmTestApplyProgress_ = 0.0;
  rightArmTestStatus_ = rightArmTestAvailable_ ? "DISARMED - arm the right arm editor to begin" : "unavailable";

  mc_rtc::log::info("[{}] ViveHandBridge loaded: neutral_body_calibration={}, wrist_pivot_compensation={}, "
                    "left_position_horizontal_fix={}, "
                    "left_position_horizontal_mode={}, linear_velocity_ff={}, angular_velocity_ff={}, "
                    "debug_hand_mapping={}, waist_offset_body=[{:.3f}, {:.3f}, {:.3f}], "
                    "hand_offset_body=[{:.3f}, {:.3f}, {:.3f}], handover={:.1f}s",
                    name(), neutralBodyCalibration_, wristPivotCompensation_, leftPositionHorizontalFix_,
                    leftPositionHorizontalMode_, useLinearVelocityFeedforward_, useAngularVelocityFeedforward_,
                    debugHandMapping_, waistReferenceOffsetBody_.x(), waistReferenceOffsetBody_.y(),
                    waistReferenceOffsetBody_.z(), handPositionOffsetBody_.x(), handPositionOffsetBody_.y(),
                    handPositionOffsetBody_.z(), trackingHandoverDuration_);

  if(!rclcpp::ok())
  {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
    ownsRclcpp_ = true;
  }

  node_ = std::make_shared<rclcpp::Node>("ana_vive_hand_bridge");
  graspEventPub_ = node_->create_publisher<std_msgs::msg::String>(graspEventTopic_, 10);
  auto controlModeQos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  controlModeSub_ = node_->create_subscription<std_msgs::msg::String>(controlModeTopic_, controlModeQos,
                                                                      [this](const std_msgs::msg::String::SharedPtr msg)
                                                                      { onControlModeCommand(msg); });
  if(experimentConditionEnabled_)
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    experimentCommandSub_ = node_->create_subscription<std_msgs::msg::String>(
        experimentCommandTopic_, qos, [this](const std_msgs::msg::String::SharedPtr msg) { onExperimentCommand(msg); });
    experimentAckPub_ = node_->create_publisher<std_msgs::msg::String>(experimentAckTopic_, qos);
    experimentStatePub_ = node_->create_publisher<std_msgs::msg::String>(experimentStateTopic_, qos);
    experimentTrialSub_ = node_->create_subscription<std_msgs::msg::String>(
        experimentTrialTopic_, 20,
        [this](const std_msgs::msg::String::SharedPtr msg) { onExperimentTrialEvent(msg); });
    mc_rtc::log::info("[{}] Waiting for experiment condition 1-{} on {} (acknowledged on {}, state on {})", name(),
                      experimentConditions_.size(), experimentCommandTopic_, experimentAckTopic_,
                      experimentStateTopic_);
    publishExperimentState("started");
  }
  if(controlMujocoAdhesion_)
  {
    // 磁力抓取只发送左右夹具的吸附强度，真正写入 MuJoCo actuator 的部分放在 mc_mujoco 里。
    adhesionPub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(adhesionTopic_, 1);
  }
  if(publishLegacyUnityTopics_)
  {
    // 额外发布 Guillaume 原版 Unity/ROS1 风格的话题，便于对比旧链路并逐步切回原始 retargetting 输入。
    left_.legacyPosePub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("avatar/left_hand/pose", 1);
    left_.legacyVelocityPub =
        node_->create_publisher<geometry_msgs::msg::AccelStamped>("avatar/left_hand/velocity", 1);
    right_.legacyPosePub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("avatar/right_hand/pose", 1);
    right_.legacyVelocityPub =
        node_->create_publisher<geometry_msgs::msg::AccelStamped>("avatar/right_hand/velocity", 1);
    leftArm_.legacyPosePub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("avatar/left_arm/pose", 1);
    leftArm_.legacyVelocityPub =
        node_->create_publisher<geometry_msgs::msg::AccelStamped>("avatar/left_arm/velocity", 1);
    rightArm_.legacyPosePub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("avatar/right_arm/pose", 1);
    rightArm_.legacyVelocityPub =
        node_->create_publisher<geometry_msgs::msg::AccelStamped>("avatar/right_arm/velocity", 1);
  }

  if(leftEnabled() && ctl.datastore().has(leftTaskName_))
  {
    left_.task = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(leftTaskName_);
  }
  else if(leftEnabled()) { mc_rtc::log::warning("[{}] Missing datastore task {}", name(), leftTaskName_); }

  if(rightEnabled() && ctl.datastore().has(rightTaskName_))
  {
    right_.task = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(rightTaskName_);
  }
  else if(rightEnabled()) { mc_rtc::log::warning("[{}] Missing datastore task {}", name(), rightTaskName_); }

  std::string rightShoulderOverrideKey = rightTaskName_;
  const std::string taskSuffix = "Task";
  if(rightShoulderOverrideKey.size() >= taskSuffix.size()
     && rightShoulderOverrideKey.compare(rightShoulderOverrideKey.size() - taskSuffix.size(), taskSuffix.size(),
                                         taskSuffix)
            == 0)
  {
    rightShoulderOverrideKey.erase(rightShoulderOverrideKey.size() - taskSuffix.size());
  }
  rightShoulderOverrideKey += "PostureOverrideTask";
  if(ctl.datastore().has(rightShoulderOverrideKey))
  {
    rightShoulderOverrideTask_ = ctl.datastore().get<std::shared_ptr<mc_tasks::PostureTask>>(rightShoulderOverrideKey);
  }

  if(ctl.robot().hasFrame(robotWaistFrame_) && ctl.robot().hasFrame(leftRobotHandFrame_)
     && ctl.robot().hasFrame(rightRobotHandFrame_))
  {
    // ViveHandBridge 在 Guillaume 的 PutHandsAboveTable 之后启动。
    // 此时记录机器人标准工作姿势下，两只手相对 BODY 的精确锚点，供人体距离校准使用。
    const auto & X_0_body = ctl.robot().frame(robotWaistFrame_).position();
    const auto X_body_left = ctl.robot().frame(leftRobotHandFrame_).position() * X_0_body.inv();
    const auto X_body_right = ctl.robot().frame(rightRobotHandFrame_).position() * X_0_body.inv();
    mc_rtc::log::info("[{}] {} work anchors relative to {}: left=[{:.6f}, {:.6f}, {:.6f}], "
                      "right=[{:.6f}, {:.6f}, {:.6f}]",
                      name(), ctl.robot().name(), robotWaistFrame_, X_body_left.translation().x(),
                      X_body_left.translation().y(), X_body_left.translation().z(), X_body_right.translation().x(),
                      X_body_right.translation().y(), X_body_right.translation().z());
  }
  else
  {
    mc_rtc::log::warning("[{}] Cannot record work anchors: missing frame {}, {} or {}", name(), robotWaistFrame_,
                         leftRobotHandFrame_, rightRobotHandFrame_);
  }

  if(leftEnabled() && ctl.datastore().has(leftArmTaskName_))
  {
    leftArm_.task = ctl.datastore().get<std::shared_ptr<mc_tasks::TransformTask>>(leftArmTaskName_);
  }
  else if(leftEnabled())
  {
    mc_rtc::log::warning("[{}] Missing datastore task {}", name(), leftArmTaskName_);
  }

  if(rightEnabled() && ctl.datastore().has(rightArmTaskName_))
  {
    rightArm_.task = ctl.datastore().get<std::shared_ptr<mc_tasks::TransformTask>>(rightArmTaskName_);
  }
  else if(rightEnabled())
  {
    mc_rtc::log::warning("[{}] Missing datastore task {}", name(), rightArmTaskName_);
  }

  if(ctl.datastore().has(headTaskName_))
  {
    headTask_ = ctl.datastore().get<std::shared_ptr<mc_tasks::TransformTask>>(headTaskName_);
  }
  else
  {
    mc_rtc::log::warning("[{}] Missing optional datastore task {}; head will not be included in GUI reset",
                         name(), headTaskName_);
  }

  // 等待首次双手确认期间，四个 retargetting task 必须保持当前机器人姿态。
  // 否则任务内部残留的 Unity 目标会在 Vive 数据接管前先拉动手臂。
  if(left_.task)
  {
    left_.zeroRobot = left_.task->frame().position();
    left_.task->target(left_.zeroRobot);
    left_.task->targetVel(sva::MotionVecd::Zero());
  }
  if(right_.task)
  {
    right_.zeroRobot = right_.task->frame().position();
    right_.task->target(right_.zeroRobot);
    right_.task->targetVel(sva::MotionVecd::Zero());
  }
  if(leftArm_.task)
  {
    leftArm_.zeroRobot = leftArm_.task->frame().position();
    leftArm_.task->target(leftArm_.zeroRobot);
    leftArm_.task->targetVel(sva::MotionVecd::Zero());
  }
  if(rightArm_.task)
  {
    rightArm_.zeroRobot = rightArm_.task->frame().position();
    rightArm_.task->target(rightArm_.zeroRobot);
    rightArm_.task->targetVel(sva::MotionVecd::Zero());
  }

  captureExperimentStartPose(ctl);

  auto addUnique = [](std::vector<std::string> & topics, const std::string & topic)
  {
    if(!topic.empty() && std::find(topics.begin(), topics.end(), topic) == topics.end()) { topics.push_back(topic); }
  };

  std::vector<std::string> controllerTopics;
  addUnique(controllerTopics, left_.topic);
  addUnique(controllerTopics, right_.topic);
  // 额外监听默认 controller topic，避免 SteamVR 重新配对后左右 topic 顺序变化。
  addUnique(controllerTopics, "/controller_1");
  addUnique(controllerTopics, "/controller_2");
  for(const auto & topic : controllerTopics)
  {
    controllerSubs_.push_back(node_->create_subscription<Controller>(
        topic, 10, [this, topic](const Controller::SharedPtr msg) { onAnyController(topic, msg); }));
  }

  std::vector<std::string> trackerTopics;
  addUnique(trackerTopics, leftArm_.topic);
  addUnique(trackerTopics, rightArm_.topic);
  addUnique(trackerTopics, waist_.topic);
  // 同时监听所有 tracker topic，再用 serial_number 匹配左肘、右肘和腰部。
  addUnique(trackerTopics, "/tracker_1");
  addUnique(trackerTopics, "/tracker_2");
  addUnique(trackerTopics, "/tracker_3");
  addUnique(trackerTopics, "/tracker_4");
  for(const auto & topic : trackerTopics)
  {
    trackerSubs_.push_back(node_->create_subscription<Tracker>(
        topic, 10, [this, topic](const Tracker::SharedPtr msg) { onAnyTracker(topic, msg); }));
  }

  if(hardwareTestAvailable_ && !initializeLeapHandTuning(ctl)) { hardwareTestAvailable_ = false; }
  if(rightArmTestAvailable_ && !initializeRightArmTuning(ctl)) { rightArmTestAvailable_ = false; }
  ringAvailable_ = initializeRingPath(ctl);
  if(leapTriggerPath_ == "ring" && !ringPathActive())
  {
    mc_rtc::log::warning("[{}] leap_trigger_path=ring requested but {}; using linear (RViz ring preview stays "
                         "available when the configuration is valid)",
                         name(),
                         !ringAvailable_ ? ringStatus_ : std::string("leap_ring.direction_verified is false"));
    leapTriggerPath_ = "linear";
  }
  right_.ringProgressInitialized = false;
  right_.ringCommandQ.clear();
  mc_rtc::log::info("[{}] right trigger path: {} (ring {})", name(), ringPathActive() ? "ring" : "linear",
                    ringStatus_);

  ctl.gui()->addElement(
      this, {"Avatar", "Vive"}, mc_rtc::gui::Label("Control state", [this]() { return controlStateName(); }),
      mc_rtc::gui::Label("Active side", [this]() -> const std::string & { return activeSide_; }),
      mc_rtc::gui::Label("Tracking started", [this]() { return trackingStarted_; }),
      mc_rtc::gui::Label("Pause menu hold [s]", [this]() { return bothMenuHoldProgress_; }),
      mc_rtc::gui::Label("Start/resume count", [this]() { return std::to_string(startResumeCount_); }),
      mc_rtc::gui::Label("Pause count", [this]() { return std::to_string(pauseCount_); }),
      mc_rtc::gui::Label("Experiment condition received", [this]() { return experimentConditionReceived_; }),
      mc_rtc::gui::Label("Experiment condition", [this]() -> const std::string & { return experimentConditionName_; }),
      mc_rtc::gui::Label("Experiment session", [this]() -> const std::string & { return experimentSessionId_; }),
      mc_rtc::gui::Label("Experiment assistance enabled", [this]() { return experimentAssistanceEnabled_; }),
      mc_rtc::gui::Label("Initial left reset", [this]() { return initialLeftResetSeen_; }),
      mc_rtc::gui::Label("Initial right reset", [this]() { return initialRightResetSeen_; }),
      mc_rtc::gui::Label("Left data", [this]() { return left_.hasData; }),
      mc_rtc::gui::Label("Right data", [this]() { return right_.hasData; }),
      mc_rtc::gui::Label("Left menu raw", [this]() { return left_.rawResetButton; }),
      mc_rtc::gui::Label("Right menu raw", [this]() { return right_.rawResetButton; }),
      mc_rtc::gui::Label("Left menu press count", [this]() { return std::to_string(left_.resetPressCount); }),
      mc_rtc::gui::Label("Right menu press count", [this]() { return std::to_string(right_.resetPressCount); }),
      mc_rtc::gui::Label("Left zeroed", [this]() { return left_.zeroed; }),
      mc_rtc::gui::Label("Right zeroed", [this]() { return right_.zeroed; }),
      mc_rtc::gui::Label("Left arm tracker", [this]() { return leftArm_.hasData; }),
      mc_rtc::gui::Label("Right arm tracker", [this]() { return rightArm_.hasData; }),
      mc_rtc::gui::Label("Waist tracker", [this]() { return waist_.hasData; }),
      mc_rtc::gui::Label("Input stale (L hand / R hand / L arm / R arm / waist)",
                         [this]() {
                           auto flag = [](bool b) { return std::string(b ? "STALE" : "ok"); };
                           return flag(left_.inputStale) + " / " + flag(right_.inputStale) + " / "
                                  + flag(leftArm_.inputStale) + " / " + flag(rightArm_.inputStale) + " / "
                                  + flag(inputIsStale(waist_.lastValidReceiveTime));
                         }),
      mc_rtc::gui::Label("Speed-limited cycles (L hand / R hand / L arm / R arm)",
                         [this]() {
                           return std::to_string(left_.rateLimitedCycles) + " / "
                                  + std::to_string(right_.rateLimitedCycles) + " / "
                                  + std::to_string(leftArm_.rateLimitedCycles) + " / "
                                  + std::to_string(rightArm_.rateLimitedCycles);
                         }),
      mc_rtc::gui::Label("Left gripper closed", [this]() { return left_.gripperClosed; }),
      mc_rtc::gui::Label("Right gripper closed", [this]() { return right_.gripperClosed; }),
      mc_rtc::gui::Label("Gripper control mode", [this]() -> const std::string & { return gripperControlMode_; }),
      mc_rtc::gui::Label("Left gripper opening target", [this]() { return left_.analogOpening; }),
      mc_rtc::gui::Label("Right gripper opening target", [this]() { return right_.analogOpening; }),
      mc_rtc::gui::Label("MuJoCo adhesion", [this]() { return controlMujocoAdhesion_; }),
      mc_rtc::gui::Label("Waist reference", [this]() { return useWaistReference_ && waist_.hasData; }),
      mc_rtc::gui::Label("Direct waist control", [this]() { return directWaistControl_; }),
      mc_rtc::gui::Label("Neutral body calibration", [this]() { return neutralBodyCalibration_; }),
      mc_rtc::gui::Label("Wrist pivot compensation", [this]() { return wristPivotCompensation_; }),
      mc_rtc::gui::NumberInput(
          "Scale", [this]() { return scale_; }, [this](double s) { scale_ = s; }),
      mc_rtc::gui::NumberInput(
          "Forward scale", [this]() { return axisScale_.x(); }, [this](double s) { axisScale_.x() = s; }),
      mc_rtc::gui::NumberInput(
          "Lateral scale", [this]() { return axisScale_.y(); }, [this](double s) { axisScale_.y() = s; }),
      mc_rtc::gui::NumberInput(
          "Vertical scale", [this]() { return axisScale_.z(); }, [this](double s) { axisScale_.z() = s; }),
      mc_rtc::gui::NumberInput(
          "Waist forward offset [m]", [this]() { return waistReferenceOffsetBody_.x(); },
          [this](double offset) { waistReferenceOffsetBody_.x() = offset; }),
      mc_rtc::gui::NumberInput(
          "Waist lateral offset [m]", [this]() { return waistReferenceOffsetBody_.y(); },
          [this](double offset) { waistReferenceOffsetBody_.y() = offset; }),
      mc_rtc::gui::NumberInput(
          "Waist vertical offset [m]", [this]() { return waistReferenceOffsetBody_.z(); },
          [this](double offset) { waistReferenceOffsetBody_.z() = offset; }),
      mc_rtc::gui::NumberInput(
          "Hand vertical offset [m]", [this]() { return handPositionOffsetBody_.z(); },
          [this](double offset) { handPositionOffsetBody_.z() = offset; }),
      mc_rtc::gui::NumberInput(
          "Max hand step [m]", [this]() { return maxStep_; }, [this](double s) { maxStep_ = std::max(0.05, s); }),
      mc_rtc::gui::NumberInput(
          "Input delay [s]", [this]() { return inputDelay_; }, [this](double d) { inputDelay_ = std::max(0.0, d); }),
      mc_rtc::gui::NumberInput(
          "Hand task stiffness (<=0: legacy 5)", [this]() { return handTaskStiffness_; },
          [this](double k) { handTaskStiffness_ = std::min(k, 200.0); }),
      mc_rtc::gui::NumberInput(
          "Arm task stiffness (<=0: legacy 5)", [this]() { return armTaskStiffness_; },
          [this](double k) { armTaskStiffness_ = std::min(k, 200.0); }));

  // This panel is disabled in every production configuration. A MuJoCo-only
  // overlay can enable it to identify a fixed hand-frame offset without
  // rebuilding or touching the physical robot configuration.
  if(handOrientationCalibrationGui_)
  {
    ctl.gui()->addElement(
        this, {"Avatar", "Vive", "MuJoCo Hand Orientation Calibration"},
        mc_rtc::gui::Label(
            "Scope", []() { return std::string("Live target-frame correction; intended for local MuJoCo only"); }),
        mc_rtc::gui::NumberSlider(
            "Left roll offset [deg]", [this]() { return leftHandOrientationOffsetRpyDeg_.x(); },
            [this](double value) {
              leftHandOrientationOffsetRpyDeg_.x() = value;
              leftHandOrientationCorrection_ = rpyDegreesToMatrix(leftHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::NumberSlider(
            "Left pitch offset [deg]", [this]() { return leftHandOrientationOffsetRpyDeg_.y(); },
            [this](double value) {
              leftHandOrientationOffsetRpyDeg_.y() = value;
              leftHandOrientationCorrection_ = rpyDegreesToMatrix(leftHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::NumberSlider(
            "Left yaw offset [deg]", [this]() { return leftHandOrientationOffsetRpyDeg_.z(); },
            [this](double value) {
              leftHandOrientationOffsetRpyDeg_.z() = value;
              leftHandOrientationCorrection_ = rpyDegreesToMatrix(leftHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::NumberSlider(
            "Right roll offset [deg]", [this]() { return rightHandOrientationOffsetRpyDeg_.x(); },
            [this](double value) {
              rightHandOrientationOffsetRpyDeg_.x() = value;
              rightHandOrientationCorrection_ = rpyDegreesToMatrix(rightHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::NumberSlider(
            "Right pitch offset [deg]", [this]() { return rightHandOrientationOffsetRpyDeg_.y(); },
            [this](double value) {
              rightHandOrientationOffsetRpyDeg_.y() = value;
              rightHandOrientationCorrection_ = rpyDegreesToMatrix(rightHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::NumberSlider(
            "Right yaw offset [deg]", [this]() { return rightHandOrientationOffsetRpyDeg_.z(); },
            [this](double value) {
              rightHandOrientationOffsetRpyDeg_.z() = value;
              rightHandOrientationCorrection_ = rpyDegreesToMatrix(rightHandOrientationOffsetRpyDeg_);
            }, -180.0, 180.0),
        mc_rtc::gui::Label("Candidate YAML", [this]() {
          std::ostringstream out;
          out << std::fixed << std::setprecision(1) << "left_hand_orientation_offset_rpy_deg: ["
              << leftHandOrientationOffsetRpyDeg_.x() << ", " << leftHandOrientationOffsetRpyDeg_.y() << ", "
              << leftHandOrientationOffsetRpyDeg_.z() << "]\nright_hand_orientation_offset_rpy_deg: ["
              << rightHandOrientationOffsetRpyDeg_.x() << ", " << rightHandOrientationOffsetRpyDeg_.y() << ", "
              << rightHandOrientationOffsetRpyDeg_.z() << "]";
          return out.str();
        }),
        mc_rtc::gui::Button("Reset left offset to 0 / 0 / 0", [this]() {
          leftHandOrientationOffsetRpyDeg_.setZero();
          leftHandOrientationCorrection_.setIdentity();
        }),
        mc_rtc::gui::Button("Reset right offset to 0 / 0 / 0", [this]() {
          rightHandOrientationOffsetRpyDeg_.setZero();
          rightHandOrientationCorrection_.setIdentity();
        }));
    mc_rtc::log::warning(
        "[{}] MuJoCo hand-orientation calibration GUI enabled; do not use this runtime configuration on hardware",
        name());
  }

  ctl.gui()->addElement(
      this, {"Avatar", "Vive", "Grasp confirmation"},
      mc_rtc::gui::Label(
          "Purpose",
          []() { return std::string("Researcher fallback; same grasp confirmation as the controller Grip button"); }),
      mc_rtc::gui::Label("Left grasp-event latch", [this]() { return left_.gripperClosed; }),
      mc_rtc::gui::Label("Right grasp-event latch", [this]() { return right_.gripperClosed; }),
      mc_rtc::gui::Label("Left grasp confirmed", [this]() { return left_.graspConfirmed; }),
      mc_rtc::gui::Label("Right grasp confirmed", [this]() { return right_.graspConfirmed; }),
      mc_rtc::gui::Label("Left confirmation count", [this]() { return std::to_string(leftGraspNotificationCount_); }),
      mc_rtc::gui::Label("Right confirmation count", [this]() { return std::to_string(rightGraspNotificationCount_); }),
      mc_rtc::gui::Label("Last result", [this]() -> const std::string & { return lastGraspNotificationStatus_; }),
      mc_rtc::gui::Button("CONFIRM LEFT hand grasped", [this]() { guiLeftGraspNotificationRequested_ = true; }),
      mc_rtc::gui::Button("CONFIRM RIGHT hand grasped", [this]() { guiRightGraspNotificationRequested_ = true; }));

  if(hardwareTestAvailable_)
  {
    addLeapHandTuningGui(ctl);
    addLeapHandTuningLogs(ctl);
  }
  if(ringAvailable_) { addRingPathGui(ctl); }
  if(rightArmTestAvailable_)
  {
    addRightArmTuningGui(ctl);
    addRightArmTuningLogs(ctl);
  }

  // Experimenter panel: reset, start permission and gripper holding state.
  ctl.gui()->addElement(
      this, {"Avatar", "Experiment"},
      mc_rtc::gui::Label("Vive control state", [this]() { return controlStateName(); }),
      mc_rtc::gui::Label("Condition", [this]() -> const std::string & { return experimentConditionName_; }),
      mc_rtc::gui::Label("Command / video delay [s]",
                         [this]() { return fmt::format("{:.2f} / {:.2f}", inputDelay_, experimentVideoDelay_); }),
      mc_rtc::gui::Label("Assistance", [this]()
                         { return fmt::format("{} ({}), model {}", experimentAssistanceScope_,
                                              experimentAssistanceHands_, experimentIntentModel_); }),
      mc_rtc::gui::Label("Trial", [this]()
                         {
                           if(experimentTrialNumber_ == 0) { return std::string("-"); }
                           return fmt::format("{} #{} {} (target {})", experimentTrialParticipant_,
                                              experimentTrialNumber_,
                                              experimentTrialActive_ ? "RUNNING" : experimentTrialOutcome_,
                                              experimentTrialTarget_.empty() ? "-" : experimentTrialTarget_);
                         }),
      mc_rtc::gui::Label("Left gripper", [this]() { return gripperHoldingLabel(left_); }),
      mc_rtc::gui::Label("Right gripper", [this]() { return gripperHoldingLabel(right_); }),
      mc_rtc::gui::Label("Reset target", []() { return std::string("controller start pose (after sweep)"); }),
      mc_rtc::gui::Label("Start pose captured", [this]() { return experimentStartPoseCaptured_; }),
      mc_rtc::gui::Label("Reset status", [this]() -> const std::string & { return experimentResetStatus_; }),
      mc_rtc::gui::Label("Reset progress", [this]() { return experimentResetProgress_; }),
      mc_rtc::gui::Label("Reset count", [this]() { return std::to_string(experimentResetCount_); }),
      mc_rtc::gui::Button("Reset to experiment start pose",
                          [this]() { requestExperimentReset("RViz button"); }),
      mc_rtc::gui::Button("Abort reset", [this]() { experimentResetAbortRequested_ = true; }));
  if(experimentStartRequiresPermission_)
  {
    ctl.gui()->addElement(
        this, {"Avatar", "Experiment"},
        mc_rtc::gui::Checkbox(
            "Participant may start (menu)", [this]() { return experimentStartPermitted_; },
            [this]()
            {
              experimentStartPermitted_ = !experimentStartPermitted_;
              experimentStartBlockedLogged_ = false;
              experimentStartStatus_ = experimentStartPermitted_ ? "allowed: waiting for two-hand menu press"
                                                                 : "blocked by experimenter";
              mc_rtc::log::info("[{}] Participant start permission {}", name(),
                                experimentStartPermitted_ ? "GRANTED" : "withdrawn");
              publishExperimentState(experimentStartPermitted_ ? "start_permitted" : "start_withdrawn");
            }),
        mc_rtc::gui::Label("Start status", [this]() -> const std::string & { return experimentStartStatus_; }));
  }
  if(gripperRestartAvailable())
  {
    // Press twice within the confirm window; the hand must be empty (the driver may recalibrate).
    gripperRestartRunId_ = std::to_string(
        std::chrono::duration_cast<std::chrono::seconds>(std::chrono::system_clock::now().time_since_epoch()).count());
    ctl.gui()->addElement(
        this, {"Avatar", "Experiment"},
        mc_rtc::gui::Label("Gripper restart helper", [this]() { return gripperRestartHelperLabel(); }),
        mc_rtc::gui::Label("Gripper restart status", [this]() -> const std::string & { return gripperRestartStatus_; }),
        mc_rtc::gui::Button("Restart LEFT gripper driver (press twice, empty hand)",
                            [this]() { pressGripperRestart("left"); }),
        mc_rtc::gui::Button("Restart RIGHT gripper driver (press twice, empty hand)",
                            [this]() { pressGripperRestart("right"); }));
  }

  // 实验日志记录实际运行参数，便于区分无延迟和有延迟试次。
  const std::string experimentLogPrefix = name() + "_experiment_";
  ctl.logger().addLogEntry(experimentLogPrefix + "input-delay-s", this, [this]() { return inputDelay_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "tracking-started", this, [this]() { return trackingStarted_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "condition-received", this,
                           [this]() { return experimentConditionReceived_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "condition", this, [this]() { return experimentCondition_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "condition-name", this,
                           [this]() -> const std::string & { return experimentConditionName_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "session-id", this,
                           [this]() -> const std::string & { return experimentSessionId_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "assistance-enabled", this,
                           [this]() { return experimentAssistanceEnabled_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "assistance-scope", this,
                           [this]() -> const std::string & { return experimentAssistanceScope_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "assistance-hands", this,
                           [this]() -> const std::string & { return experimentAssistanceHands_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "intent-model", this,
                           [this]() -> const std::string & { return experimentIntentModel_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "video-delay-s", this, [this]() { return experimentVideoDelay_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "reset-active", this, [this]() { return experimentResetActive_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "reset-count", this, [this]() { return experimentResetCount_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "start-permitted", this,
                           [this]() { return experimentStartPermitted_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "trial-number", this, [this]() { return experimentTrialNumber_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "trial-active", this, [this]() { return experimentTrialActive_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "trial-participant", this,
                           [this]() -> const std::string & { return experimentTrialParticipant_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "trial-target", this,
                           [this]() -> const std::string & { return experimentTrialTarget_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "gripper-restart-count", this,
                           [this]() { return gripperRestartSeq_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "gripper-restart-side", this,
                           [this]() -> const std::string & { return gripperRestartLastSide_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "gripper-restart-state", this,
                           [this]() -> const std::string & { return gripperRestartLastState_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "trial-outcome", this,
                           [this]() -> const std::string & { return experimentTrialOutcome_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "linear-velocity-feedforward", this,
                           [this]() { return useLinearVelocityFeedforward_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "angular-velocity-feedforward", this,
                           [this]() { return useAngularVelocityFeedforward_; });
  ctl.logger().addLogEntry(experimentLogPrefix + "linear-velocity-gain", this,
                           [this]() { return linearVelocityGain_; });

  // 输入安全层：用于事后判断限速是否影响了正常操作，以及何时出现输入中断。
  const std::string safetyLogPrefix = name() + "_input-safety_";
  ctl.logger().addLogEntry(safetyLogPrefix + "left-hand-stale", this, [this]() { return left_.inputStale; });
  ctl.logger().addLogEntry(safetyLogPrefix + "right-hand-stale", this, [this]() { return right_.inputStale; });
  ctl.logger().addLogEntry(safetyLogPrefix + "left-arm-stale", this, [this]() { return leftArm_.inputStale; });
  ctl.logger().addLogEntry(safetyLogPrefix + "right-arm-stale", this, [this]() { return rightArm_.inputStale; });
  ctl.logger().addLogEntry(safetyLogPrefix + "left-hand-limited-cycles", this,
                           [this]() { return static_cast<double>(left_.rateLimitedCycles); });
  ctl.logger().addLogEntry(safetyLogPrefix + "right-hand-limited-cycles", this,
                           [this]() { return static_cast<double>(right_.rateLimitedCycles); });
  ctl.logger().addLogEntry(safetyLogPrefix + "left-arm-limited-cycles", this,
                           [this]() { return static_cast<double>(leftArm_.rateLimitedCycles); });
  ctl.logger().addLogEntry(safetyLogPrefix + "right-arm-limited-cycles", this,
                           [this]() { return static_cast<double>(rightArm_.rateLimitedCycles); });
  ctl.logger().addLogEntry(name() + "_hand-task-stiffness", this, [this]() { return handTaskStiffness_; });
  ctl.logger().addLogEntry(name() + "_arm-task-stiffness", this, [this]() { return armTaskStiffness_; });

  setupVelocityValidation(ctl);

  mc_rtc::log::success("[{}] Subscribed hands: {} ({}), {} ({})", name(), left_.topic, left_.serial, right_.topic,
                       right_.serial);
  mc_rtc::log::success("[{}] Subscribed trackers: left arm {} ({}), right arm {} ({}), waist {} ({})", name(),
                       leftArm_.topic, leftArm_.serial, rightArm_.topic, rightArm_.serial, waist_.topic, waist_.serial);
}

bool ViveHandBridge::run(mc_control::fsm::Controller & ctl)
{
  controlTime_ += ctl.timeStep;
  // Must run every cycle: the retargeting states that own these tasks run before this bridge and
  // reset the stiffness to their minimum each cycle.
  applyTaskStiffness();
  rclcpp::spin_some(node_);
  processHardwareTestRequests(ctl);
  processRightArmTestRequests(ctl);
  const bool guiLeftGraspNotification = guiLeftGraspNotificationRequested_;
  const bool guiRightGraspNotification = guiRightGraspNotificationRequested_;
  guiLeftGraspNotificationRequested_ = false;
  guiRightGraspNotificationRequested_ = false;
  applyPendingControlModeCommand();
  applyPendingExperimentCommand(ctl);
  updateDelayedInputs();

  const bool leftReset = leftEnabled() && resetPressed(left_);
  const bool rightReset = rightEnabled() && resetPressed(right_);
  // ROS may deliver both the press and release during one spin_some(). Consume the
  // callback-level latch so that a short menu press cannot disappear between cycles.
  const bool leftResetRising = left_.resetPressPending || (leftReset && !left_.previousResetButton);
  const bool rightResetRising = right_.resetPressPending || (rightReset && !right_.previousResetButton);
  left_.resetPressPending = false;
  right_.resetPressPending = false;
  const bool activeMenuReleased = (!leftEnabled() || !leftReset) && (!rightEnabled() || !rightReset);
  if(activeMenuReleased)
  {
    menuActionArmed_ = true;
    bothMenuHoldStartTime_ = -1.0;
    bothMenuHoldProgress_ = 0.0;
  }

  processGripperRestart(ctl);
  processExperimentReset(ctl);
  if(experimentResetActive_)
  {
    if(hardwareTestArmed_) { disarmHardwareTest("automatically disarmed because experiment reset started"); }
    if(rightArmTestArmed_) { disarmRightArmTest(ctl, "automatically disarmed because experiment reset started"); }
    if(guiLeftGraspNotification || guiRightGraspNotification)
    {
      lastGraspNotificationStatus_ = "RViz confirmation ignored during experiment reset";
      mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
    }
    left_.previousResetButton = leftReset;
    right_.previousResetButton = rightReset;
    output("OK");
    return true;
  }

  const bool simultaneousPress = left_.resetPressTime >= 0.0 && right_.resetPressTime >= 0.0
                                 && std::abs(left_.resetPressTime - right_.resetPressTime) <= twoHandPressWindow_;
  const bool singleSidePress =
      (leftEnabled() && !rightEnabled() && leftResetRising) || (rightEnabled() && !leftEnabled() && rightResetRising);
  const bool startChord =
      menuActionArmed_
      && (activeSide_ == "both" ? (simultaneousPress && (leftResetRising || rightResetRising)) : singleSidePress);

  if(trackingStarted_)
  {
    const bool holdChord = activeSide_ == "both" ? (leftReset && rightReset) : (leftReset || rightReset);
    if(menuActionArmed_ && holdChord)
    {
      if(bothMenuHoldStartTime_ < 0.0) { bothMenuHoldStartTime_ = now(); }
      bothMenuHoldProgress_ = std::max(0.0, now() - bothMenuHoldStartTime_);
      if(bothMenuHoldProgress_ >= twoHandPauseHoldDuration_)
      {
        pauseTracking();
        menuActionArmed_ = false;
        ++pauseCount_;
        mc_rtc::log::warning("[{}] Vive control paused by two-hand menu hold", name());
      }
    }
    else
    {
      bothMenuHoldStartTime_ = -1.0;
      bothMenuHoldProgress_ = 0.0;
    }
  }
  else if(((!requireInitialTwoHandReset_ && !trackingEverStarted_) || startChord) && !experimentStartPermitted_)
  {
    // The participant pressed menu before the experimenter allowed the next trial.
    experimentStartStatus_ = "menu ignored: tick 'Participant may start' first";
    if(!experimentStartBlockedLogged_)
    {
      experimentStartBlockedLogged_ = true;
      mc_rtc::log::warning("[{}] Start chord ignored: participant start is not permitted in RViz", name());
    }
    menuActionArmed_ = false;
  }
  else if((!requireInitialTwoHandReset_ && !trackingEverStarted_) || startChord)
  {
    if(startOrResumeTracking(ctl))
    {
      initialLeftResetSeen_ = leftEnabled();
      initialRightResetSeen_ = rightEnabled();
      menuActionArmed_ = false;
      ++startResumeCount_;
      experimentStartStatus_ = "running";
      experimentStartBlockedLogged_ = false;
    }
  }

  left_.previousResetButton = leftReset;
  right_.previousResetButton = rightReset;

  if(trackingStarted_ && hardwareTestArmed_)
  {
    disarmHardwareTest("automatically disarmed because VIVE tracking started");
  }
  if(trackingStarted_ && rightArmTestArmed_)
  {
    disarmRightArmTest(ctl, "automatically disarmed because VIVE tracking started");
  }

  if(!trackingStarted_)
  {
    if(guiLeftGraspNotification || guiRightGraspNotification)
    {
      lastGraspNotificationStatus_ = "RViz confirmation ignored: Vive tracking is not running";
      mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
    }
    holdCurrentTargets();
    updateHardwareTestGripper(ctl);
    updateRightArmTest(ctl);
    output("OK");
    return true;
  }

  const bool leftGripper = gripperPressed(left_);
  const bool rightGripper = gripperPressed(right_);
  if(gripperControlMode_ == "toggle_grip" && leftEnabled() && !leftReset && leftGripper && !left_.previousGripperButton)
  {
    left_.gripperCommandActive = true;
    left_.gripperClosed = !left_.gripperClosed;
    if(!left_.gripperClosed) { left_.graspConfirmed = false; }
    mc_rtc::log::info("[{}] Left gripper {}", name(), left_.gripperClosed ? "closed" : "open");
    publishGraspEvent("left", left_.gripperClosed ? "gripper_closed" : "gripper_opened", left_.latest.trigger);
  }
  if(gripperControlMode_ == "toggle_grip" && rightEnabled() && !rightReset && rightGripper
     && !right_.previousGripperButton)
  {
    right_.gripperCommandActive = true;
    right_.gripperClosed = !right_.gripperClosed;
    if(!right_.gripperClosed) { right_.graspConfirmed = false; }
    mc_rtc::log::info("[{}] Right gripper {}", name(), right_.gripperClosed ? "closed" : "open");
    publishGraspEvent("right", right_.gripperClosed ? "gripper_closed" : "gripper_opened", right_.latest.trigger);
  }
  // 复位/启动键按住期间将夹具输入视为已经消费，松开时不会产生伪上升沿。
  left_.previousGripperButton = leftReset ? true : leftGripper;
  right_.previousGripperButton = rightReset ? true : rightGripper;

  if(gripperControlMode_ == "analog_trigger")
  {
    if(leftEnabled()) { updateAnalogGraspState(left_, "left"); }
    if(rightEnabled()) { updateAnalogGraspState(right_, "right"); }
  }

  const bool leftGraspNotification = graspNotificationPressed(left_);
  const bool rightGraspNotification = graspNotificationPressed(right_);
  const bool leftControllerNotification = leftGraspNotification && !left_.previousGraspNotificationButton;
  const bool rightControllerNotification = rightGraspNotification && !right_.previousGraspNotificationButton;
  if(leftEnabled() && (leftControllerNotification || guiLeftGraspNotification))
  {
    confirmGrasp(left_, "left", guiLeftGraspNotification ? "RViz" : "Grip", guiLeftGraspNotification);
  }
  else if(guiLeftGraspNotification)
  {
    lastGraspNotificationStatus_ = "RViz LEFT confirmation ignored: left side is disabled";
    mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
  }
  if(rightEnabled() && (rightControllerNotification || guiRightGraspNotification))
  {
    confirmGrasp(right_, "right", guiRightGraspNotification ? "RViz" : "Grip", guiRightGraspNotification);
  }
  else if(guiRightGraspNotification)
  {
    lastGraspNotificationStatus_ = "RViz RIGHT confirmation ignored: right side is disabled";
    mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
  }
  left_.previousGraspNotificationButton = leftGraspNotification;
  right_.previousGraspNotificationButton = rightGraspNotification;

  if(leftEnabled())
  {
    updateHand(ctl, left_);
    updateArm(ctl, leftArm_);
  }
  if(rightEnabled())
  {
    updateHand(ctl, right_);
    updateArm(ctl, rightArm_);
  }
  updateGrippers(ctl);
  publishAdhesionCommand();

  output("OK");
  return true;
}

void ViveHandBridge::teardown(mc_control::fsm::Controller & ctl)
{
  disarmHardwareTest("controller state stopped");
  disarmRightArmTest(ctl, "controller state stopped");
  ctl.datastore().remove(name() + "::tracking_started");
  if(ctl.datastore().has("ANA::Vive::tracking_started")) { ctl.datastore().remove("ANA::Vive::tracking_started"); }
  if(ctl.datastore().has("ANA::Vive::control_mode")) { ctl.datastore().remove("ANA::Vive::control_mode"); }
  if(experimentConditionEnabled_)
  {
    const std::vector<std::string> keys = {experimentConditionKey_, experimentConditionNameKey_,
                                           experimentSessionKey_,   experimentAssistanceKey_,
                                           experimentDelayKey_,     experimentConditionReadyKey_,
                                           experimentAssistanceLeftKey_, experimentAssistanceRightKey_,
                                           experimentAssistanceScopeKey_, experimentIntentModelKey_,
                                           experimentVideoDelayKey_};
    for(const auto & key : keys)
    {
      if(ctl.datastore().has(key)) { ctl.datastore().remove(key); }
    }
  }
  if(ctl.datastore().has(experimentResetCountKey_)) { ctl.datastore().remove(experimentResetCountKey_); }
  ctl.gui()->removeElements(this);
  ctl.logger().removeLogEntries(this);
  for(const auto & entry : velocityValidationLogEntries_)
  {
    ctl.logger().removeLogEntry(entry);
  }
  velocityValidationLogEntries_.clear();
  left_.sub.reset();
  right_.sub.reset();
  leftArm_.sub.reset();
  rightArm_.sub.reset();
  waist_.sub.reset();
  controllerSubs_.clear();
  trackerSubs_.clear();
  adhesionPub_.reset();
  graspEventPub_.reset();
  experimentCommandSub_.reset();
  experimentAckPub_.reset();
  controlModeSub_.reset();
  node_.reset();
  if(ownsRclcpp_)
  {
    rclcpp::shutdown();
  }
}

void ViveHandBridge::onController(HandState & hand, const Controller::SharedPtr msg)
{
  if(!hand.serial.empty() && msg->serial_number != hand.serial)
  {
    return;
  }
  pushSample(hand, *msg);
}

ViveHandBridge::HandState * ViveHandBridge::routeController(const std::string & topic, const Controller & msg)
{
  // Same routing as before: serial number first, then topic. A configured serial
  // still rejects a different controller that happens to publish on that topic.
  if(!left_.serial.empty() && msg.serial_number == left_.serial) { return &left_; }
  if(!right_.serial.empty() && msg.serial_number == right_.serial) { return &right_; }
  if(topic == left_.topic && (left_.serial.empty() || msg.serial_number == left_.serial)) { return &left_; }
  if(topic == right_.topic && (right_.serial.empty() || msg.serial_number == right_.serial)) { return &right_; }
  return nullptr;
}

void ViveHandBridge::onAnyController(const std::string & topic, const Controller::SharedPtr msg)
{
  HandState * hand = routeController(topic, *msg);
  if(!hand)
  {
    return;
  }
  if(!msg->pose_is_valid)
  {
    // Lost tracking (e.g. occluded controller): keep the pose frozen but still read
    // the menu button so that the pause gesture keeps working.
    updateRawButtons(*hand, *msg);
    return;
  }
  onController(*hand, msg);
}

void ViveHandBridge::updateRawButtons(HandState & hand, const Controller & msg)
{
  const double receiveTime = now();
  hand.rawResetButton = msg.menu_button;
  if(msg.menu_button && !hand.previousReceivedResetButton)
  {
    hand.resetPressPending = true;
    hand.resetPressTime = receiveTime;
    ++hand.resetPressCount;
  }
  hand.previousReceivedResetButton = msg.menu_button;
  hand.lastRawReceiveTime = receiveTime;
}

bool ViveHandBridge::rawButtonsFresh(const HandState & hand) const
{
  return hand.lastRawReceiveTime >= 0.0 && (rawButtonTimeout_ <= 0.0 || now() - hand.lastRawReceiveTime <= rawButtonTimeout_);
}

void ViveHandBridge::applyTaskStiffness()
{
  // TransformTask::stiffness() also sets critical damping (2 * sqrt(k)).
  if(handTaskStiffness_ > 0.0)
  {
    if(left_.task) { left_.task->stiffness(handTaskStiffness_); }
    if(right_.task) { right_.task->stiffness(handTaskStiffness_); }
  }
  if(armTaskStiffness_ > 0.0)
  {
    if(leftArm_.task) { leftArm_.task->stiffness(armTaskStiffness_); }
    if(rightArm_.task) { rightArm_.task->stiffness(armTaskStiffness_); }
  }
}

bool ViveHandBridge::inputIsStale(double lastValidReceiveTime) const
{
  return inputStaleTimeout_ > 0.0
         && (lastValidReceiveTime < 0.0 || now() - lastValidReceiveTime > inputStaleTimeout_);
}

sva::PTransformd ViveHandBridge::rateLimitTarget(const sva::PTransformd & current,
                                                 const sva::PTransformd & target,
                                                 double dt,
                                                 uint64_t & limitedCycles) const
{
  if(!target.translation().allFinite() || !target.rotation().allFinite())
  {
    // Never forward a non-finite target to the QP; keep the previous one.
    ++limitedCycles;
    return current;
  }
  bool limited = false;
  Eigen::Vector3d translation = target.translation();
  if(targetMaxLinearSpeed_ > 0.0)
  {
    const Eigen::Vector3d delta = target.translation() - current.translation();
    const double maxStep = targetMaxLinearSpeed_ * dt;
    const double distance = delta.norm();
    if(distance > maxStep)
    {
      translation = current.translation() + delta * (maxStep / distance);
      limited = limited || distance - maxStep > rateLimitReportLinear_;
    }
  }
  Eigen::Matrix3d rotation = target.rotation();
  if(targetMaxAngularSpeed_ > 0.0)
  {
    // Slerp is convention independent, so it works directly on the sva rotation matrices.
    const Eigen::Quaterniond from(current.rotation());
    const Eigen::Quaterniond to(target.rotation());
    const double angle = from.angularDistance(to);
    const double maxStep = targetMaxAngularSpeed_ * dt;
    if(angle > maxStep && angle > 1e-9)
    {
      rotation = from.slerp(maxStep / angle, to).normalized().toRotationMatrix();
      limited = limited || angle - maxStep > rateLimitReportAngular_;
    }
  }
  if(limited) { ++limitedCycles; }
  return sva::PTransformd(rotation, translation);
}

sva::MotionVecd ViveHandBridge::clampFeedforwardVelocity(const sva::MotionVecd & velocity) const
{
  Eigen::Vector3d angular = velocity.angular();
  Eigen::Vector3d linear = velocity.linear();
  if(!angular.allFinite()) { angular.setZero(); }
  if(!linear.allFinite()) { linear.setZero(); }
  if(targetMaxAngularSpeed_ > 0.0 && angular.norm() > targetMaxAngularSpeed_)
  {
    angular *= targetMaxAngularSpeed_ / angular.norm();
  }
  if(targetMaxLinearSpeed_ > 0.0 && linear.norm() > targetMaxLinearSpeed_)
  {
    linear *= targetMaxLinearSpeed_ / linear.norm();
  }
  return sva::MotionVecd(angular, linear);
}

void ViveHandBridge::onTracker(TrackerState & tracker, const Tracker::SharedPtr msg)
{
  if(!tracker.serial.empty() && msg->serial_number != tracker.serial)
  {
    return;
  }
  if(!msg->pose_is_valid)
  {
    return;
  }
  pushSample(tracker, *msg);
}

void ViveHandBridge::onAnyTracker(const std::string & topic, const Tracker::SharedPtr msg)
{
  if(!msg->pose_is_valid)
  {
    return;
  }
  if(!waist_.serial.empty() && msg->serial_number == waist_.serial)
  {
    onTracker(waist_, msg);
    return;
  }
  if(!leftArm_.serial.empty() && msg->serial_number == leftArm_.serial)
  {
    onTracker(leftArm_, msg);
    return;
  }
  if(!rightArm_.serial.empty() && msg->serial_number == rightArm_.serial)
  {
    onTracker(rightArm_, msg);
    return;
  }
  if(topic == waist_.topic)
  {
    onTracker(waist_, msg);
    return;
  }
  if(topic == leftArm_.topic)
  {
    onTracker(leftArm_, msg);
    return;
  }
  if(topic == rightArm_.topic)
  {
    onTracker(rightArm_, msg);
  }
}

void ViveHandBridge::onExperimentCommand(const std_msgs::msg::String::SharedPtr msg)
{
  const std::string & command = msg->data;
  const auto separator = command.find(':');
  const std::string conditionText = command.substr(0, separator);

  int condition = 0;
  try
  {
    condition = std::stoi(conditionText);
  }
  catch(const std::exception &)
  {
    mc_rtc::log::warning("[{}] Ignoring invalid experiment command '{}'", name(), command);
    return;
  }

  if(!findExperimentCondition(condition))
  {
    mc_rtc::log::warning("[{}] Experiment condition must be 1-{}; received '{}'", name(),
                         experimentConditions_.size(), command);
    return;
  }

  const std::string session = separator == std::string::npos || separator + 1 >= command.size()
                                  ? "condition-" + std::to_string(condition)
                                  : command.substr(separator + 1);
  if(experimentConditionReceived_ && condition == experimentCondition_ && session == experimentSessionId_)
  {
    return;
  }
  if(pendingExperimentCommand_ && condition == pendingExperimentCondition_ && session == pendingExperimentSessionId_)
  {
    return;
  }

  pendingExperimentCondition_ = condition;
  pendingExperimentSessionId_ = session;
  pendingExperimentCommand_ = true;
}

void ViveHandBridge::onControlModeCommand(const std_msgs::msg::String::SharedPtr msg)
{
  std::string mode = msg->data;
  std::transform(mode.begin(), mode.end(), mode.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  mode.erase(0, mode.find_first_not_of(" \t\r\n"));
  const auto last = mode.find_last_not_of(" \t\r\n");
  if(last != std::string::npos) { mode.erase(last + 1); }
  if(mode != "both" && mode != "left" && mode != "right")
  {
    mc_rtc::log::warning("[{}] Ignoring invalid Vive control mode '{}'; expected both, left or right", name(),
                         msg->data);
    return;
  }
  if(mode == activeSide_ || (pendingControlModeCommand_ && mode == pendingControlMode_)) { return; }
  pendingControlMode_ = mode;
  pendingControlModeCommand_ = true;
}

void ViveHandBridge::applyPendingControlModeCommand()
{
  if(!pendingControlModeCommand_) { return; }
  if(trackingStarted_)
  {
    mc_rtc::log::warning("[{}] Rejecting Vive control mode change {} -> {} while tracking is RUNNING; pause first",
                         name(), activeSide_, pendingControlMode_);
    pendingControlModeCommand_ = false;
    return;
  }

  const std::string previous = activeSide_;
  activeSide_ = pendingControlMode_;
  pendingControlModeCommand_ = false;
  holdAndRearmTracking();
  mc_rtc::log::success("[{}] Vive control mode changed {} -> {}; waiting for fresh required device data and menu",
                       name(), previous, activeSide_);
}

void ViveHandBridge::applyPendingExperimentCommand(mc_control::fsm::Controller & ctl)
{
  if(!experimentConditionEnabled_ || !pendingExperimentCommand_)
  {
    return;
  }

  const bool replacingActiveSession = experimentConditionReceived_ && trackingStarted_;
  if(replacingActiveSession && experimentRejectConditionWhileRunning_)
  {
    // Conditions change only between trials: pause (or reset) first, then send the condition again.
    pendingExperimentCommand_ = false;
    mc_rtc::log::warning("[{}] Condition {} ({}) rejected: Vive control is RUNNING; pause first and send it again",
                         name(), pendingExperimentCondition_, pendingExperimentSessionId_);
    publishExperimentState(fmt::format("condition_rejected:{}", pendingExperimentCondition_));
    return;
  }
  if(experimentRearmOnCommand_)
  {
    holdAndRearmTracking();
    if(replacingActiveSession)
    {
      mc_rtc::log::warning("[{}] New experiment session received; holding the current targets until both menu "
                           "buttons are confirmed again",
                           name());
    }
  }
  else
  {
    clearInputHistories();
  }

  const ExperimentConditionSpec * spec = findExperimentCondition(pendingExperimentCondition_);
  if(!spec)
  {
    pendingExperimentCommand_ = false;
    return;
  }
  experimentCondition_ = spec->id;
  experimentSessionId_ = pendingExperimentSessionId_;
  experimentConditionName_ = spec->name;
  experimentAssistanceScope_ = spec->assistance;
  experimentAssistanceHands_ = spec->hands;
  experimentIntentModel_ = spec->intentModel;
  experimentAssistanceEnabled_ = spec->assistance != "none";
  inputDelay_ = spec->commandDelay;
  experimentVideoDelay_ = spec->videoDelay;
  experimentConditionReceived_ = true;
  pendingExperimentCommand_ = false;
  headZeroPendingForSession_ = true;
  if(experimentStartRequiresPermission_)
  {
    experimentStartPermitted_ = false;
    experimentStartBlockedLogged_ = false;
    experimentStartStatus_ = "blocked: new condition, tick 'Participant may start'";
  }

  ctl.datastore().get<int>(experimentConditionKey_) = experimentCondition_;
  ctl.datastore().get<std::string>(experimentConditionNameKey_) = experimentConditionName_;
  ctl.datastore().get<std::string>(experimentSessionKey_) = experimentSessionId_;
  ctl.datastore().get<bool>(experimentAssistanceKey_) = experimentAssistanceEnabled_;
  ctl.datastore().get<double>(experimentDelayKey_) = inputDelay_;
  ctl.datastore().get<bool>(experimentConditionReadyKey_) = true;
  ctl.datastore().get<bool>(experimentAssistanceLeftKey_) = experimentAssistanceEnabled_ && spec->hands == "both";
  ctl.datastore().get<bool>(experimentAssistanceRightKey_) = experimentAssistanceEnabled_;
  ctl.datastore().get<std::string>(experimentAssistanceScopeKey_) = experimentAssistanceScope_;
  ctl.datastore().get<std::string>(experimentIntentModelKey_) = experimentIntentModel_;
  ctl.datastore().get<double>(experimentVideoDelayKey_) = experimentVideoDelay_;

  if(experimentAckPub_)
  {
    // "condition;session;delay;assistance" -- consumed by operator_pc/experiment_console.py
    std_msgs::msg::String ack;
    ack.data = fmt::format("{};{};{:.2f};{}", experimentCondition_, experimentSessionId_, inputDelay_,
                           experimentAssistanceEnabled_ ? 1 : 0);
    experimentAckPub_->publish(ack);
  }
  mc_rtc::log::success("[{}] Experiment session {}: condition {} ({}), command delay={:.2f}s, video delay={:.2f}s, "
                       "assistance={} ({}), intent model={}",
                       name(), experimentSessionId_, experimentCondition_, experimentConditionName_, inputDelay_,
                       experimentVideoDelay_, experimentAssistanceScope_, experimentAssistanceHands_,
                       experimentIntentModel_);
  publishExperimentState("condition");
  if(experimentResetOnCondition_) { requestExperimentReset(fmt::format("condition {}", experimentCondition_)); }
}

void ViveHandBridge::holdAndRearmTracking()
{
  pauseTracking();
  initialLeftResetSeen_ = false;
  initialRightResetSeen_ = false;
  initialWaitingForDataLogged_ = false;
  menuActionArmed_ = false;
  clearInputHistories();
}

void ViveHandBridge::holdCurrentTargets()
{
  auto holdTarget = [](auto & state) {
    if(state.task)
    {
      state.task->target(state.zeroRobot);
      state.task->targetVel(sva::MotionVecd::Zero());
    }
    state.previousTargetValid = false;
    state.heldTargetVelocity = sva::MotionVecd::Zero();
  };
  holdTarget(left_);
  holdTarget(right_);
  holdTarget(leftArm_);
  holdTarget(rightArm_);
  if(headTask_)
  {
    headTask_->targetVel(sva::MotionVecd::Zero());
  }
}

bool ViveHandBridge::startOrResumeTracking(mc_control::fsm::Controller & ctl)
{
  const bool experimentReady = !experimentConditionRequired_ || experimentConditionReceived_;
  const bool waistReady = !useWaistReference_ || waist_.hasData;
  const bool requireActiveArmTrackers = initialZeroRequiresArmTrackers_ || activeSide_ != "both";
  const bool armsReady = !requireActiveArmTrackers
                         || ((!leftEnabled() || leftArm_.hasData) && (!rightEnabled() || rightArm_.hasData));
  const bool handsReady = (!leftEnabled() || (left_.hasData && left_.task))
                          && (!rightEnabled() || (right_.hasData && right_.task));
  if(!experimentReady || !waistReady || !armsReady || !handsReady)
  {
    if(!initialWaitingForDataLogged_)
    {
      initialWaitingForDataLogged_ = true;
      mc_rtc::log::warning("[{}] Cannot start/resume Vive control: condition={}, hands={}, waist={}, arms={}",
                           name(), experimentReady, handsReady, waistReady, armsReady);
    }
    return false;
  }

  const bool firstStart = !trackingEverStarted_;
  if(!directWaistControl_ && firstStart)
  {
    setZero(ctl);
    if((leftEnabled() && !left_.zeroed) || (rightEnabled() && !right_.zeroed))
    {
      return false;
    }
  }
  if(directWaistControl_ && (firstStart || headZeroPendingForSession_))
  {
    headZeroPendingForSession_ = false;
    const std::string headZeroRequestKey = "ANA::ViveHeadBridge::zero_request";
    if(ctl.datastore().has(headZeroRequestKey))
    {
      // Only the HMD needs an initial relative heading. Hand/arm control remains
      // direct waist-relative and never establishes a button-triggered hand zero.
      ctl.datastore().get<bool>(headZeroRequestKey) = true;
    }
  }

  trackingStarted_ = true;
  trackingPaused_ = false;
  trackingEverStarted_ = true;
  // 开始/继续时从保持姿态平滑过渡到操作者手位（只影响这一段，不影响之后的连续跟随）。
  trackingHandoverStartTime_ = trackingHandoverDuration_ > 0.0 ? controlTime_ : -1.0;
  autoZeroDone_ = true;
  zeroRequested_ = false;
  initialWaitingForDataLogged_ = false;
  left_.previousTargetValid = false;
  right_.previousTargetValid = false;
  leftArm_.previousTargetValid = false;
  rightArm_.previousTargetValid = false;
  // The speed limiter starts from the held pose (zeroRobot) on start/resume.
  left_.lastCommandValid = false;
  right_.lastCommandValid = false;
  leftArm_.lastCommandValid = false;
  rightArm_.lastCommandValid = false;
  left_.heldTargetVelocity = sva::MotionVecd::Zero();
  right_.heldTargetVelocity = sva::MotionVecd::Zero();
  leftArm_.heldTargetVelocity = sva::MotionVecd::Zero();
  rightArm_.heldTargetVelocity = sva::MotionVecd::Zero();
  left_.previousGripperButton = true;
  right_.previousGripperButton = true;
  left_.previousGraspNotificationButton = graspNotificationPressed(left_);
  right_.previousGraspNotificationButton = graspNotificationPressed(right_);
  if(gripperControlMode_ == "analog_trigger")
  {
    if(leftEnabled() && left_.gripperReady) { left_.gripperCommandActive = true; }
    if(rightEnabled() && right_.gripperReady) { right_.gripperCommandActive = true; }
  }
  mc_rtc::log::success("[{}] Vive control {}", name(), firstStart ? "started" : "resumed");
  return true;
}

void ViveHandBridge::pauseTracking()
{
  auto captureAndHold = [](auto & state) {
    if(state.task)
    {
      // 保持本桥最后一次下发的目标。task->target() 在本周期已被 RelativeRetargetting
      // 写成它自己的旧目标，用它作为保持姿态会让手在暂停时被拉回该旧姿态。
      state.zeroRobot = state.lastCommandValid ? state.lastCommand : state.task->target();
      state.lastCommandValid = false;
      state.task->targetVel(sva::MotionVecd::Zero());
    }
    state.previousTargetValid = false;
    state.heldTargetVelocity = sva::MotionVecd::Zero();
  };
  captureAndHold(left_);
  captureAndHold(right_);
  captureAndHold(leftArm_);
  captureAndHold(rightArm_);
  if(headTask_)
  {
    headTask_->targetVel(sva::MotionVecd::Zero());
  }
  trackingStarted_ = false;
  trackingPaused_ = trackingEverStarted_;
  trackingHandoverStartTime_ = -1.0;
  bothMenuHoldStartTime_ = -1.0;
  bothMenuHoldProgress_ = 0.0;
}

void ViveHandBridge::captureExperimentStartPose(mc_control::fsm::Controller & ctl)
{
  if(!left_.task || !right_.task || !leftArm_.task || !rightArm_.task)
  {
    experimentResetStatus_ = "start pose unavailable: missing retargetting task";
    return;
  }
  experimentStartLeftHand_ = left_.task->target();
  experimentStartRightHand_ = right_.task->target();
  experimentStartLeftArm_ = leftArm_.task->target();
  experimentStartRightArm_ = rightArm_.task->target();
  if(headTask_)
  {
    experimentStartHead_ = headTask_->target();
  }
  auto posture = ctl.getPostureTask(ctl.robot().name());
  experimentStartPosture_ = posture->posture();
  const auto & currentQ = ctl.robot().mbc().q;
  // Keep the posture task's floating-base entry untouched. Record measured joint
  // coordinates so the reset target is the actual safe startup posture.
  for(size_t joint = 1; joint < experimentStartPosture_.size() && joint < currentQ.size(); ++joint)
  {
    if(experimentStartPosture_[joint].size() == currentQ[joint].size())
    {
      experimentStartPosture_[joint] = currentQ[joint];
    }
  }
  experimentStartPoseCaptured_ = true;
  experimentResetStatus_ = "ready";
  mc_rtc::log::success("[{}] Captured controller start pose for between-trial reset", name());
}

namespace
{
double smoothstep(double x)
{
  const double r = std::clamp(x, 0.0, 1.0);
  return r * r * (3.0 - 2.0 * r);
}

// Lift-first path: during [0, liftFraction] only the height rises to max(from.z, to.z); afterwards
// the pose moves (horizontally, and down if needed) to the target while the orientation turns.
sva::PTransformd liftFirstInterpolation(const sva::PTransformd & from,
                                        const sva::PTransformd & to,
                                        double ratio,
                                        double liftFraction)
{
  sva::PTransformd lifted = from;
  lifted.translation().z() = std::max(from.translation().z(), to.translation().z());
  if(liftFraction <= 0.0) { return sva::interpolate(from, to, smoothstep(ratio)); }
  if(ratio < liftFraction) { return sva::interpolate(from, lifted, smoothstep(ratio / liftFraction)); }
  return sva::interpolate(lifted, to, smoothstep((ratio - liftFraction) / (1.0 - liftFraction)));
}

double poseTranslationDistance(const sva::PTransformd & a, const sva::PTransformd & b)
{
  return (a.translation() - b.translation()).norm();
}

double poseRotationDistance(const sva::PTransformd & a, const sva::PTransformd & b)
{
  return Eigen::Quaterniond(a.rotation()).angularDistance(Eigen::Quaterniond(b.rotation()));
}
} // namespace

void ViveHandBridge::processExperimentReset(mc_control::fsm::Controller & ctl)
{
  if(experimentResetAbortRequested_)
  {
    experimentResetAbortRequested_ = false;
    experimentResetRequested_ = false;
    if(experimentResetActive_)
    {
      experimentResetActive_ = false;
      pauseTracking();
      experimentResetStatus_ = "aborted; holding current pose";
      mc_rtc::log::warning("[{}] Experiment pose reset aborted", name());
      publishExperimentState("reset_aborted");
    }
  }

  if(experimentResetRequested_)
  {
    experimentResetRequested_ = false;
    if(experimentResetActive_)
    {
      mc_rtc::log::info("[{}] Reset request ({}) ignored: a reset is already running", name(),
                        experimentResetReason_);
    }
    else if(trackingStarted_ && !experimentResetPausesTracking_)
    {
      experimentResetStatus_ = "rejected: pause Vive control first";
      mc_rtc::log::warning("[{}] Reset rejected while Vive control is running", name());
    }
    else if(!experimentStartPoseCaptured_)
    {
      experimentResetStatus_ = "rejected: start pose is unavailable";
    }
    else if(left_.task && right_.task && leftArm_.task && rightArm_.task)
    {
      if(trackingStarted_)
      {
        // The experimenter's reset wins over the participant: hold first, then move.
        pauseTracking();
        ++pauseCount_;
        mc_rtc::log::warning("[{}] Vive control paused for the experiment reset", name());
      }
      menuActionArmed_ = false;
      // zeroRobot is the held operator target (without any shared-autonomy offset).
      experimentResetFromLeftHand_ = left_.zeroRobot;
      experimentResetFromRightHand_ = right_.zeroRobot;
      experimentResetFromLeftArm_ = leftArm_.zeroRobot;
      experimentResetFromRightArm_ = rightArm_.zeroRobot;
      if(headTask_)
      {
        experimentResetFromHead_ = headTask_->target();
      }
      auto posture = ctl.getPostureTask(ctl.robot().name());
      experimentResetFromPosture_ = posture->posture();
      const auto & currentQ = ctl.robot().mbc().q;
      for(size_t joint = 1; joint < experimentResetFromPosture_.size() && joint < currentQ.size(); ++joint)
      {
        if(experimentResetFromPosture_[joint].size() == currentQ[joint].size())
        {
          experimentResetFromPosture_[joint] = currentQ[joint];
        }
      }

      const std::array<std::pair<const sva::PTransformd *, const sva::PTransformd *>, 4> pairs = {
          {{&experimentResetFromLeftHand_, &experimentStartLeftHand_},
           {&experimentResetFromRightHand_, &experimentStartRightHand_},
           {&experimentResetFromLeftArm_, &experimentStartLeftArm_},
           {&experimentResetFromRightArm_, &experimentStartRightArm_}}};
      double maxTranslation = 0.0;
      double maxRotation = 0.0;
      double maxLift = 0.0;
      for(const auto & pair : pairs)
      {
        maxTranslation = std::max(maxTranslation, poseTranslationDistance(*pair.first, *pair.second));
        maxRotation = std::max(maxRotation, poseRotationDistance(*pair.first, *pair.second));
        maxLift = std::max(maxLift, pair.second->translation().z() - pair.first->translation().z());
      }
      if(headTask_)
      {
        maxRotation = std::max(maxRotation, poseRotationDistance(experimentResetFromHead_, experimentStartHead_));
      }
      const bool alreadyThere = maxTranslation < experimentResetNearTranslation_
                                && maxRotation < mc_rtc::constants::toRad(experimentResetNearRotationDeg_);
      experimentResetActiveDuration_ = alreadyThere ? experimentResetShortDuration_ : experimentResetDuration_;
      experimentResetActiveLiftFraction_ = maxLift > 0.01 ? experimentResetLiftFraction_ : 0.0;

      openGrippersForReset(ctl);
      ++experimentResetCount_;
      ctl.datastore().get<int>(experimentResetCountKey_) = experimentResetCount_;
      if(experimentStartRequiresPermission_)
      {
        experimentStartPermitted_ = false;
        experimentStartBlockedLogged_ = false;
        experimentStartStatus_ = "blocked: reset, tick 'Participant may start'";
      }

      experimentResetStartTime_ = now();
      experimentResetProgress_ = 0.0;
      experimentResetActive_ = true;
      trackingPaused_ = true;
      experimentResetStatus_ = fmt::format("resetting ({})", experimentResetReason_);
      mc_rtc::log::warning("[{}] Reset #{} ({}): returning to the start pose over {:.1f}s (max {:.3f} m, {:.1f} deg, "
                           "lift {:.3f} m)",
                           name(), experimentResetCount_, experimentResetReason_, experimentResetActiveDuration_,
                           maxTranslation, mc_rtc::constants::toDeg(maxRotation), std::max(0.0, maxLift));
      publishExperimentState("reset_started");
    }
  }

  if(!experimentResetActive_)
  {
    return;
  }

  const double rawRatio = (now() - experimentResetStartTime_) / experimentResetActiveDuration_;
  const double ratio = std::clamp(rawRatio, 0.0, 1.0);
  const double smoothRatio = smoothstep(ratio);
  const double lift = experimentResetActiveLiftFraction_;
  experimentResetProgress_ = ratio;

  left_.zeroRobot = liftFirstInterpolation(experimentResetFromLeftHand_, experimentStartLeftHand_, ratio, lift);
  right_.zeroRobot = liftFirstInterpolation(experimentResetFromRightHand_, experimentStartRightHand_, ratio, lift);
  leftArm_.zeroRobot = liftFirstInterpolation(experimentResetFromLeftArm_, experimentStartLeftArm_, ratio, lift);
  rightArm_.zeroRobot = liftFirstInterpolation(experimentResetFromRightArm_, experimentStartRightArm_, ratio, lift);
  if(headTask_)
  {
    headTask_->target(sva::interpolate(experimentResetFromHead_, experimentStartHead_, smoothRatio));
    headTask_->targetVel(sva::MotionVecd::Zero());
    // ViveHeadBridge 暂停时保持 hold_target；复位过程中同步更新，复位结束后头停在开始姿态。
    const std::string headHoldKey = "ANA::ViveHeadBridge::hold_target";
    if(ctl.datastore().has(headHoldKey))
    {
      ctl.datastore().get<sva::PTransformd>(headHoldKey) = headTask_->target();
    }
  }
  holdCurrentTargets();

  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(posture && experimentResetFromPosture_.size() == experimentStartPosture_.size())
  {
    auto target = experimentResetFromPosture_;
    for(size_t joint = 0; joint < target.size(); ++joint)
    {
      if(target[joint].size() != experimentStartPosture_[joint].size())
      {
        continue;
      }
      for(size_t dof = 0; dof < target[joint].size(); ++dof)
      {
        target[joint][dof] = (1.0 - smoothRatio) * experimentResetFromPosture_[joint][dof]
                             + smoothRatio * experimentStartPosture_[joint][dof];
      }
    }
    posture->posture(target);
  }

  if(ratio >= 1.0)
  {
    experimentResetActive_ = false;
    experimentResetStatus_ = experimentStartRequiresPermission_
                                 ? "complete; tick 'Participant may start', then two-hand menu press"
                                 : "complete; waiting for two-hand menu press";
    experimentResetProgress_ = 1.0;
    mc_rtc::log::success("[{}] Experiment pose reset #{} complete", name(), experimentResetCount_);
    publishExperimentState("reset_complete");
  }
}

std::string ViveHandBridge::controlStateName() const
{
  if(experimentResetActive_)
  {
    return "RESETTING";
  }
  if(trackingStarted_)
  {
    return "RUNNING";
  }
  if(trackingPaused_)
  {
    return "PAUSED";
  }
  return "READY";
}

void ViveHandBridge::clearInputHistories()
{
  auto clearTracker = [](auto & state) {
    state.history.clear();
    state.hasData = false;
    state.latestSampleTime = 0.0;
    state.lastValidReceiveTime = -1.0;
    state.inputStale = false;
    state.previousTargetValid = false;
    state.heldTargetVelocity = sva::MotionVecd::Zero();
  };
  clearTracker(left_);
  clearTracker(right_);
  clearTracker(leftArm_);
  clearTracker(rightArm_);
  clearTracker(waist_);

  left_.rawResetButton = false;
  right_.rawResetButton = false;
  left_.lastRawReceiveTime = -1.0;
  right_.lastRawReceiveTime = -1.0;
  left_.previousReceivedResetButton = false;
  right_.previousReceivedResetButton = false;
  left_.resetPressPending = false;
  right_.resetPressPending = false;
  left_.resetPressTime = -1.0;
  right_.resetPressTime = -1.0;
  left_.previousResetButton = false;
  right_.previousResetButton = false;
  // A grip/trigger already held while a new condition is selected must not become a fresh command.
  left_.previousGripperButton = true;
  right_.previousGripperButton = true;
  left_.previousGraspNotificationButton = true;
  right_.previousGraspNotificationButton = true;
}

std::string ViveHandBridge::experimentConditionName(int condition) const
{
  const ExperimentConditionSpec * spec = findExperimentCondition(condition);
  return spec ? spec->name : "invalid";
}

const ViveHandBridge::ExperimentConditionSpec * ViveHandBridge::findExperimentCondition(int condition) const
{
  for(const auto & spec : experimentConditions_)
  {
    if(spec.id == condition) { return &spec; }
  }
  return nullptr;
}

void ViveHandBridge::loadExperimentConditions(const mc_rtc::Configuration & config, bool legacyConditionsAllowed)
{
  // configure() runs once per configuration layer: only a layer that names the list replaces it.
  // With no list at all, start() calls this again with an empty configuration for the legacy table.
  if(!config.has("experiment_conditions"))
  {
    if(!experimentConditions_.empty() || !legacyConditionsAllowed) { return; }
    // Legacy 2 x 2 design: 1/2 without delay, 3/4 delayed; 2/4 with right-hand pre-grasp assistance.
    const double d = experimentDelayedInputSeconds_;
    experimentConditions_ = {{1, "no-delay / no-assistance", 0.0, 0.0, "none", "right", "none"},
                             {2, "no-delay / assistance", 0.0, 0.0, "pre_grasp", "right", "hmm"},
                             {3, fmt::format("{:.1f}s-delay / no-assistance", d), d, 0.0, "none", "right", "none"},
                             {4, fmt::format("{:.1f}s-delay / assistance", d), d, 0.0, "pre_grasp", "right", "hmm"}};
    return;
  }
  experimentConditions_.clear();
  const std::vector<mc_rtc::Configuration> entries = config("experiment_conditions");
  for(size_t i = 0; i < entries.size(); ++i)
  {
    const auto & entry = entries[i];
    ExperimentConditionSpec spec;
    spec.id = static_cast<int>(i) + 1;
    entry("id", spec.id);
    entry("command_delay", spec.commandDelay);
    entry("video_delay", spec.videoDelay);
    entry("assistance", spec.assistance);
    entry("hands", spec.hands);
    entry("intent_model", spec.intentModel);
    spec.commandDelay = std::clamp(spec.commandDelay, 0.0, 5.0);
    spec.videoDelay = std::clamp(spec.videoDelay, 0.0, 5.0);
    if(spec.assistance != "none" && spec.assistance != "pre_grasp" && spec.assistance != "pre_and_post_grasp")
    {
      mc_rtc::log::error_and_throw<std::runtime_error>(
          "[{}] experiment condition {}: assistance '{}' must be none, pre_grasp or pre_and_post_grasp", name(),
          spec.id, spec.assistance);
    }
    if(spec.hands != "right" && spec.hands != "both")
    {
      mc_rtc::log::error_and_throw<std::runtime_error>("[{}] experiment condition {}: hands '{}' must be right or both",
                                                       name(), spec.id, spec.hands);
    }
    if(spec.intentModel != "none" && spec.intentModel != "hmm" && spec.intentModel != "chmm")
    {
      mc_rtc::log::error_and_throw<std::runtime_error>(
          "[{}] experiment condition {}: intent_model '{}' must be none, hmm or chmm", name(), spec.id,
          spec.intentModel);
    }
    if(spec.id < 1 || findExperimentCondition(spec.id))
    {
      mc_rtc::log::error_and_throw<std::runtime_error>("[{}] experiment condition id {} is invalid or duplicated",
                                                       name(), spec.id);
    }
    spec.name = fmt::format("{:.1f}s round trip / {}", spec.commandDelay + spec.videoDelay,
                            spec.assistance == "none" ? std::string("no assistance")
                                                      : fmt::format("{} {} ({})", spec.intentModel, spec.assistance,
                                                                    spec.hands));
    entry("name", spec.name);
    experimentConditions_.push_back(spec);
  }
  if(experimentConditions_.empty())
  {
    mc_rtc::log::error_and_throw<std::runtime_error>("[{}] experiment_conditions is empty", name());
  }
}

namespace
{
std::string jsonEscape(const std::string & text)
{
  std::string out;
  for(const char c : text)
  {
    if(c == '"' || c == '\\') { out += '\\'; }
    if(static_cast<unsigned char>(c) < 0x20) { continue; }
    out += c;
  }
  return out;
}
} // namespace

void ViveHandBridge::publishExperimentState(const std::string & event)
{
  if(!experimentStatePub_) { return; }
  std_msgs::msg::String msg;
  msg.data = fmt::format(
      "{{\"event\":\"{}\",\"time\":{:.3f},\"condition\":{},\"name\":\"{}\",\"session\":\"{}\","
      "\"command_delay\":{:.3f},\"video_delay\":{:.3f},\"assistance\":\"{}\",\"hands\":\"{}\","
      "\"intent_model\":\"{}\",\"reset_count\":{},\"start_permitted\":{},\"state\":\"{}\"}}",
      jsonEscape(event), now(), experimentCondition_, jsonEscape(experimentConditionName_),
      jsonEscape(experimentSessionId_), inputDelay_, experimentVideoDelay_, experimentAssistanceScope_,
      experimentAssistanceHands_, experimentIntentModel_, experimentResetCount_,
      experimentStartPermitted_ ? "true" : "false", controlStateName());
  experimentStatePub_->publish(msg);
}

void ViveHandBridge::onExperimentTrialEvent(const std_msgs::msg::String::SharedPtr msg)
{
  try
  {
    const auto event = mc_rtc::Configuration::fromData(msg->data);
    const std::string kind = event("event", std::string{});
    if(kind != "begin" && kind != "end") { return; }
    experimentTrialNumber_ = event("trial", 0);
    experimentTrialParticipant_ = event("participant", std::string{});
    experimentTrialTarget_ = event("target", std::string{});
    experimentTrialActive_ = kind == "begin";
    experimentTrialOutcome_ = kind == "end" ? event("outcome", std::string{}) : std::string{};
    mc_rtc::log::info("[{}] Trial {} #{} {} (target {}{}{})", name(), experimentTrialParticipant_,
                      experimentTrialNumber_, kind, experimentTrialTarget_, kind == "end" ? ", " : "",
                      experimentTrialOutcome_);
  }
  catch(const std::exception & e)
  {
    mc_rtc::log::warning("[{}] Ignoring trial event '{}': {}", name(), msg->data, e.what());
  }
}

void ViveHandBridge::requestExperimentReset(const std::string & reason)
{
  experimentResetReason_ = reason;
  experimentResetRequested_ = true;
}

void ViveHandBridge::openGrippersForReset(mc_control::fsm::Controller & ctl)
{
  releaseHandGripper(ctl, left_, leftGripper_, "left", experimentResetOpensGrippers_);
  releaseHandGripper(ctl, right_, rightGripper_, "right", experimentResetOpensGrippers_);
}

void ViveHandBridge::releaseHandGripper(mc_control::fsm::Controller & ctl,
                                        HandState & hand,
                                        const std::string & gripperName,
                                        const std::string & side,
                                        bool commandOpen)
{
  if(hand.contactHoldReported)
  {
    publishGraspEvent(side, "contact_release", 0.0);
    hand.contactHoldReported = false;
  }
  if(hand.gripperClosed || hand.graspConfirmed) { publishGraspEvent(side, "gripper_opened", 0.0); }
  hand.contactHold = false;
  hand.contactLagTime = 0.0;
  hand.gripperClosed = false;
  hand.graspConfirmed = false;
  hand.analogOpeningInitialized = false;
  hand.ringCommandQ.clear();
  hand.ringProgressInitialized = false;
  // Re-activated by the next start; until then the gripper keeps the open target below.
  hand.gripperCommandActive = false;
  if(commandOpen && controlGrippers_ && hand.gripperReady && ctl.robot().hasGripper(gripperName))
  {
    ctl.robot().gripper(gripperName).setTargetOpening(openValue_);
  }
}

namespace
{

double wallTime()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string upperSide(const std::string & side)
{
  std::string out = side;
  for(auto & c : out) { c = static_cast<char>(std::toupper(static_cast<unsigned char>(c))); }
  return out;
}

} // namespace

bool ViveHandBridge::gripperRestartAvailable() const
{
  return gripperRestartEnabled_ && controlGrippers_ && gripperProfile_ == "sake2";
}

void ViveHandBridge::pressGripperRestart(const std::string & side)
{
  if(gripperRestartArmedSide_ == side && gripperRestartArmedTime_ >= 0.0
     && controlTime_ - gripperRestartArmedTime_ <= gripperRestartConfirmWindow_)
  {
    gripperRestartArmedSide_.clear();
    gripperRestartArmedTime_ = -1.0;
    gripperRestartPendingSide_ = side;
    return;
  }
  gripperRestartArmedSide_ = side;
  gripperRestartArmedTime_ = controlTime_;
  gripperRestartStatus_ = fmt::format("press RESTART {} again within {:.0f} s to confirm (hand must be empty)",
                                      upperSide(side), gripperRestartConfirmWindow_);
}

std::string ViveHandBridge::gripperRestartHelperLabel() const
{
  if(gripperRestartHelperTime_ <= 0.0)
  {
    return "NOT RUNNING (start control_pc/run_gripper_restart_helper on the Control PC)";
  }
  const double age = wallTime() - gripperRestartHelperTime_;
  if(age > 5.0) { return fmt::format("NOT SEEN for {:.0f} s", age); }
  return fmt::format("running (mode {})", gripperRestartHelperMode_.empty() ? "?" : gripperRestartHelperMode_);
}

void ViveHandBridge::processGripperRestart(mc_control::fsm::Controller & ctl)
{
  if(!gripperRestartAvailable()) { return; }
  if(controlTime_ - gripperRestartLastPoll_ >= gripperRestartPollPeriod_)
  {
    gripperRestartLastPoll_ = controlTime_;
    pollGripperRestartStatus(ctl);
  }
  if(!gripperRestartArmedSide_.empty() && controlTime_ - gripperRestartArmedTime_ > gripperRestartConfirmWindow_)
  {
    gripperRestartStatus_ = fmt::format("{} restart not confirmed (expired)", upperSide(gripperRestartArmedSide_));
    gripperRestartArmedSide_.clear();
    gripperRestartArmedTime_ = -1.0;
  }
  if(gripperRestartPendingSide_.empty()) { return; }
  const std::string side = gripperRestartPendingSide_;
  gripperRestartPendingSide_.clear();

  auto reject = [&](const std::string & why)
  {
    gripperRestartStatus_ = fmt::format("{} restart rejected: {}", upperSide(side), why);
    mc_rtc::log::warning("[{}] Gripper driver restart ({}) rejected: {}", name(), side, why);
  };
  // A helper that died while running must not block the buttons for ever.
  const bool restartBusy = gripperRestartLastState_ == "running"
                           && controlTime_ - gripperRestartLastRequestTime_ < 60.0;
  if(!gripperRestartAnswered_ || restartBusy)
  {
    reject(fmt::format("the {} restart is still in progress", gripperRestartLastSide_));
    return;
  }
  if(controlTime_ - gripperRestartLastRequestTime_ < gripperRestartCooldown_)
  {
    reject(fmt::format("wait {:.0f} s between restarts",
                       gripperRestartCooldown_ - (controlTime_ - gripperRestartLastRequestTime_)));
    return;
  }
  if(gripperRestartHelperTime_ <= 0.0 || wallTime() - gripperRestartHelperTime_ > 5.0)
  {
    reject("helper not running on the Control PC");
    return;
  }

  if(trackingStarted_)
  {
    pauseTracking();
    ++pauseCount_;
    mc_rtc::log::warning("[{}] Vive control paused for the {} gripper driver restart", name(), side);
  }
  // Only the experiment variants gate the start; elsewhere there is no checkbox to grant it again.
  if(experimentStartRequiresPermission_ && experimentStartPermitted_)
  {
    experimentStartPermitted_ = false;
    experimentStartBlockedLogged_ = false;
    experimentStartStatus_ = "blocked: gripper driver restart";
  }
  // Open target first: the restarted driver re-arms towards it instead of closing again.
  if(side == "left") { releaseHandGripper(ctl, left_, leftGripper_, side, true); }
  else { releaseHandGripper(ctl, right_, rightGripper_, side, true); }

  ++gripperRestartSeq_;
  const std::string id = fmt::format("{}-{}", gripperRestartRunId_, gripperRestartSeq_);
  const std::string tmp = gripperRestartRequestFile_ + ".tmp";
  bool written = false;
  {
    std::ofstream out(tmp, std::ios::trunc);
    if(out)
    {
      out << fmt::format("{{\"id\":\"{}\",\"side\":\"{}\",\"time\":{:.3f},\"source\":\"{}\"}}\n", id, side,
                         wallTime(), jsonEscape(name()));
      written = static_cast<bool>(out);
    }
  }
  if(!written || std::rename(tmp.c_str(), gripperRestartRequestFile_.c_str()) != 0)
  {
    gripperRestartStatus_ = fmt::format("{} restart failed: cannot write {}", upperSide(side), gripperRestartRequestFile_);
    mc_rtc::log::error("[{}] {}", name(), gripperRestartStatus_);
    return;
  }
  gripperRestartLastId_ = id;
  gripperRestartLastSide_ = side;
  gripperRestartLastRequestTime_ = controlTime_;
  gripperRestartAnswered_ = false;
  gripperRestartLastState_ = "sent";
  gripperRestartStatus_ = fmt::format("{}: request {} sent, waiting for the helper", upperSide(side), gripperRestartSeq_);
  mc_rtc::log::warning("[{}] Gripper driver restart requested for the {} hand (request {})", name(), side, id);
  publishExperimentState("gripper_restart_request:" + side);
}

void ViveHandBridge::pollGripperRestartStatus(mc_control::fsm::Controller & ctl)
{
  std::ifstream in(gripperRestartStatusFile_);
  if(!in)
  {
    gripperRestartHelperTime_ = 0.0;
  }
  else
  {
    std::stringstream buffer;
    buffer << in.rdbuf();
    try
    {
      const auto status = mc_rtc::Configuration::fromData(buffer.str());
      gripperRestartHelperTime_ = status("helper_time", 0.0);
      gripperRestartHelperMode_ = status("helper_mode", std::string{});
      const std::string id = status("id", std::string{});
      const std::string state = status("state", std::string{});
      if(!gripperRestartLastId_.empty() && id == gripperRestartLastId_ && !state.empty()
         && state != gripperRestartLastState_)
      {
        const std::string message = status("message", std::string{});
        gripperRestartLastState_ = state;
        gripperRestartAnswered_ = true;
        gripperRestartStatus_ = fmt::format("{}: {}{}{}", upperSide(gripperRestartLastSide_), state,
                                            message.empty() ? "" : " - ", message);
        if(state == "ok")
        {
          mc_rtc::log::success("[{}] Gripper driver restart {}: {}", name(), gripperRestartLastSide_, message);
          // The old driver stopped the encoder; command the open target again for the new one.
          auto & hand = gripperRestartLastSide_ == "left" ? left_ : right_;
          const auto & gripperName = gripperRestartLastSide_ == "left" ? leftGripper_ : rightGripper_;
          if(!hand.gripperCommandActive) { releaseHandGripper(ctl, hand, gripperName, gripperRestartLastSide_, true); }
        }
        else if(state == "running") { mc_rtc::log::info("[{}] Gripper driver restart running", name()); }
        else
        {
          mc_rtc::log::error("[{}] Gripper driver restart {} {}: {}", name(), gripperRestartLastSide_, state, message);
        }
        publishExperimentState("gripper_restart_" + state + ":" + gripperRestartLastSide_);
      }
    }
    catch(const std::exception &)
    {
      // Partial write or foreign content: try again at the next poll.
    }
  }
  if(!gripperRestartAnswered_ && controlTime_ - gripperRestartLastRequestTime_ > gripperRestartAnswerTimeout_)
  {
    gripperRestartAnswered_ = true;
    gripperRestartLastState_ = "no_answer";
    gripperRestartStatus_ = fmt::format("{}: no answer from the helper within {:.0f} s (check its terminal)",
                                        upperSide(gripperRestartLastSide_), gripperRestartAnswerTimeout_);
    mc_rtc::log::error("[{}] {}", name(), gripperRestartStatus_);
  }
}

std::string ViveHandBridge::openingPairLabel(const HandState & hand) const
{
  if(std::isnan(hand.contactCommandOpening) || std::isnan(hand.contactMeasuredOpening)) { return "n/a"; }
  return fmt::format("{:.1f} / {:.1f} (diff {:+.1f})", 100.0 * hand.contactCommandOpening,
                     100.0 * hand.contactMeasuredOpening,
                     100.0 * (hand.contactMeasuredOpening - hand.contactCommandOpening));
}

std::string ViveHandBridge::gripperHoldingLabel(const HandState & hand) const
{
  if(!sakeContactHoldActive()) { return "n/a (no contact detection)"; }
  if(hand.contactHold)
  {
    return fmt::format("HOLDING (stopped at {:.1f} deg)", mc_rtc::constants::toDeg(hand.contactHoldQ));
  }
  return "free";
}

void ViveHandBridge::updateDelayedInputs()
{
  // inputDelay_ 为 0 时使用最新样本；大于 0 时从历史队列中取延迟后的样本。
  selectDelayedSample(left_);
  selectDelayedSample(right_);
  selectDelayedSample(waist_);
  selectDelayedSample(leftArm_);
  selectDelayedSample(rightArm_);
}

double ViveHandBridge::now() const
{
  if(node_)
  {
    return node_->now().seconds();
  }
  return 0.0;
}

void ViveHandBridge::pushSample(HandState & state, const Controller & msg)
{
  const double sampleTime = now();
  updateRawButtons(state, msg);
  state.lastValidReceiveTime = sampleTime;
  state.history.push_back({sampleTime, msg});
  if(inputDelay_ <= 0.0)
  {
    state.latest = msg;
    state.latestSampleTime = sampleTime;
    state.hasData = msg.pose_is_valid;
  }
}

void ViveHandBridge::pushSample(TrackerState & state, const Tracker & msg)
{
  const double sampleTime = now();
  state.lastValidReceiveTime = sampleTime;
  state.history.push_back({sampleTime, msg});
  if(inputDelay_ <= 0.0)
  {
    state.latest = msg;
    state.latestSampleTime = sampleTime;
    state.hasData = msg.pose_is_valid;
  }
}

template<typename StateT>
void ViveHandBridge::selectDelayedSample(StateT & state)
{
  if(state.history.empty())
  {
    return;
  }

  if(inputDelay_ <= 0.0)
  {
    // 无延迟模式只保留最新帧，避免历史队列无限增长。
    while(state.history.size() > 1)
    {
      state.history.pop_front();
    }
    return;
  }

  const double targetTime = now() - inputDelay_;
  while(state.history.size() > 1 && state.history[1].time <= targetTime)
  {
    state.history.pop_front();
  }

  if(state.history.front().time <= targetTime)
  {
    state.latest = state.history.front().msg;
    state.latestSampleTime = state.history.front().time;
    state.hasData = state.latest.pose_is_valid;
  }
  else
  {
    state.hasData = false;
  }

  const double keepWindow = inputDelay_ + 2.0;
  const double oldestUseful = now() - keepWindow;
  while(state.history.size() > 1 && state.history.front().time < oldestUseful)
  {
    state.history.pop_front();
  }
}

Eigen::Vector3d ViveHandBridge::vivePosition(const Controller & msg) const
{
  return {static_cast<double>(msg.pose_matrix[3]), static_cast<double>(msg.pose_matrix[7]),
          static_cast<double>(msg.pose_matrix[11])};
}

Eigen::Matrix3d ViveHandBridge::viveRotation(const Controller & msg) const
{
  Eigen::Matrix3d r;
  r << static_cast<double>(msg.pose_matrix[0]), static_cast<double>(msg.pose_matrix[1]),
      static_cast<double>(msg.pose_matrix[2]), static_cast<double>(msg.pose_matrix[4]),
      static_cast<double>(msg.pose_matrix[5]), static_cast<double>(msg.pose_matrix[6]),
      static_cast<double>(msg.pose_matrix[8]), static_cast<double>(msg.pose_matrix[9]),
      static_cast<double>(msg.pose_matrix[10]);
  return r;
}

Eigen::Vector3d ViveHandBridge::controllerHandOffset(const HandState & hand) const
{
  return (&hand == &left_) ? leftControllerHandOffset_ : rightControllerHandOffset_;
}

Eigen::Vector3d ViveHandBridge::trackerPosition(const Tracker & msg) const
{
  return {static_cast<double>(msg.pose_matrix[3]), static_cast<double>(msg.pose_matrix[7]),
          static_cast<double>(msg.pose_matrix[11])};
}

Eigen::Matrix3d ViveHandBridge::trackerRotation(const Tracker & msg) const
{
  Eigen::Matrix3d r;
  r << static_cast<double>(msg.pose_matrix[0]), static_cast<double>(msg.pose_matrix[1]),
      static_cast<double>(msg.pose_matrix[2]), static_cast<double>(msg.pose_matrix[4]),
      static_cast<double>(msg.pose_matrix[5]), static_cast<double>(msg.pose_matrix[6]),
      static_cast<double>(msg.pose_matrix[8]), static_cast<double>(msg.pose_matrix[9]),
      static_cast<double>(msg.pose_matrix[10]);
  return r;
}

Eigen::Vector3d ViveHandBridge::relativeHandPosition(const HandState & hand) const
{
  const Eigen::Matrix3d handRotation = viveRotation(hand.latest);
  // OpenVR 给出的 controller 位置是手柄内部追踪原点，不一定等于操作者手掌/手腕参考点。
  // 这里用手柄本地坐标下的固定偏移，把控制点从手柄原点移到更接近人手的位置；
  // 这样纯旋转手腕时，目标球不会因为手柄原点偏移而画出很大的弧线。
  // 自然站立校准使用录制时的 controller 追踪原点，先不叠加旧实验得到的手掌 offset。
  // 这样位置方向校准和运行时使用的是同一个几何点，避免旧 offset 再次耦合平移与旋转。
  const Eigen::Vector3d offset = neutralBodyCalibration_ ? Eigen::Vector3d::Zero() : controllerHandOffset(hand);
  const Eigen::Vector3d handPosition = vivePosition(hand.latest) + handRotation * offset;
  if(useWaistReference_ && waist_.hasData)
  {
    // 有腰部 tracker 时，把手柄位置转到腰部局部坐标，减小 base station 摆放变化的影响。
    return trackerRotation(waist_.latest).transpose() * (handPosition - trackerPosition(waist_.latest));
  }
  return handPosition;
}

Eigen::Matrix3d ViveHandBridge::relativeHandRotation(const HandState & hand) const
{
  const Eigen::Matrix3d handRotation = viveRotation(hand.latest);
  if(useWaistReference_ && waist_.hasData)
  {
    // 姿态也转到腰部局部坐标；这样操作者/基站整体转向时，手腕相对身体的方向仍然一致。
    return trackerRotation(waist_.latest).transpose() * handRotation;
  }
  return handRotation;
}

Eigen::Matrix3d ViveHandBridge::relativeTrackerRotation(const TrackerState & tracker) const
{
  const Eigen::Matrix3d rotation = trackerRotation(tracker.latest);
  if(useWaistReference_ && waist_.hasData)
  {
    // 肘部 tracker 的姿态同样使用腰部局部坐标，避免直接依赖 SteamVR 世界坐标。
    return trackerRotation(waist_.latest).transpose() * rotation;
  }
  return rotation;
}

Eigen::Vector3d ViveHandBridge::mapDeltaToRobot(const Eigen::Vector3d & delta, bool leftHand, bool applyMaxStep) const
{
  Eigen::Vector3d out;
  // Vive 的前后/左右/上下轴与 HRP4CR 机器人坐标不同，这里做固定轴映射。
  out << delta.z(), -delta.y(), delta.x();
  if(leftHand && leftPositionHorizontalFix_)
  {
    // 现场调试用的左手水平面修正。不同 mode 只改变水平面 x/y，
    // 上下 z 保持不变；这样可以只改 yaml 重启程序，不需要每次重新编译。
    const double x = out.x();
    const double y = out.y();
    switch(leftPositionHorizontalMode_)
    {
      case 1:
        out.x() = y;
        out.y() = -x;
        break;
      case 2:
        out.x() = -y;
        out.y() = x;
        break;
      case 3:
        out.x() = y;
        out.y() = x;
        break;
      case 4:
        out.x() = -y;
        out.y() = -x;
        break;
      case 5:
        out.y() = -y;
        break;
      case 6:
        out.x() = -x;
        break;
      case 7:
        out.x() = -x;
        out.y() = -y;
        break;
      default:
        break;
    }
  }
  out = scale_ * axisScale_.cwiseProduct(out);
  if(applyMaxStep && out.norm() > maxStep_)
  {
    out = out.normalized() * maxStep_;
  }
  return out;
}

Eigen::Vector3d ViveHandBridge::mapWaistRelativePositionToRobot(const Eigen::Vector3d & position, bool leftHand) const
{
  // direct waist 模式使用离线录制动作拟合出的固定坐标变换：
  // 输入是 Vive waist tracker 局部坐标下的手部位置，输出是机器人 BODY 坐标下的 [前后, 左右, 上下]。
  Eigen::Vector3d out = (neutralBodyCalibration_ ? neutralBodyFromWaist_ : waistToRobotPosition_) * position;
  if(!neutralBodyCalibration_ && directWaistKeepHandSide_)
  {
    // 只修正左右手落在身体中线反侧的问题。
    // 这里不翻转“左右移动趋势”，而是保持左手目标在 BODY 左侧、右手目标在 BODY 右侧。
    out.y() = leftHand ? std::abs(out.y()) : -std::abs(out.y());
  }
  if(!neutralBodyCalibration_ && leftHand && leftPositionHorizontalFix_)
  {
    const double x = out.x();
    const double y = out.y();
    switch(leftPositionHorizontalMode_)
    {
      case 1:
        out.x() = y;
        out.y() = -x;
        break;
      case 2:
        out.x() = -y;
        out.y() = x;
        break;
      case 3:
        out.x() = y;
        out.y() = x;
        break;
      case 4:
        out.x() = -y;
        out.y() = -x;
        break;
      case 5:
        out.y() = -y;
        break;
      case 6:
        out.x() = -x;
        break;
      case 7:
        out.x() = -x;
        out.y() = -y;
        break;
      default:
        break;
    }
  }
  return scale_ * axisScale_.cwiseProduct(out);
}

Eigen::Matrix3d ViveHandBridge::rpyDegreesToMatrix(const Eigen::Vector3d & rpyDegrees) const
{
  const double degToRad = M_PI / 180.0;
  const Eigen::AngleAxisd roll(rpyDegrees.x() * degToRad, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(rpyDegrees.y() * degToRad, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(rpyDegrees.z() * degToRad, Eigen::Vector3d::UnitZ());
  return (yaw * pitch * roll).toRotationMatrix();
}

sva::PTransformd ViveHandBridge::blendFromTrackingHold(const sva::PTransformd & held,
                                                       const sva::PTransformd & target) const
{
  if(trackingHandoverStartTime_ < 0.0 || trackingHandoverDuration_ <= 0.0)
  {
    return target;
  }
  const double rawRatio = (controlTime_ - trackingHandoverStartTime_) / trackingHandoverDuration_;
  const double ratio = std::clamp(rawRatio, 0.0, 1.0);
  // 三次平滑步进使接管开始和结束时速度都回到零，避免第一帧产生冲击。
  const double smoothRatio = ratio * ratio * (3.0 - 2.0 * ratio);
  const Eigen::Vector3d translation =
      (1.0 - smoothRatio) * held.translation() + smoothRatio * target.translation();
  const Eigen::Quaterniond heldRotation(held.rotation());
  const Eigen::Quaterniond targetRotation(target.rotation());
  const Eigen::Matrix3d rotation = heldRotation.slerp(smoothRatio, targetRotation).normalized().toRotationMatrix();
  return sva::PTransformd(rotation, translation);
}

Eigen::Vector3d ViveHandBridge::rotationVectorFromMatrix(const Eigen::Matrix3d & rotation) const
{
  Eigen::AngleAxisd angleAxis(rotation);
  return angleAxis.angle() * angleAxis.axis();
}

Eigen::Matrix3d ViveHandBridge::matrixFromRotationVector(const Eigen::Vector3d & rotationVector) const
{
  const double angle = rotationVector.norm();
  if(angle < 1e-12)
  {
    return Eigen::Matrix3d::Identity();
  }
  return Eigen::AngleAxisd(angle, rotationVector / angle).toRotationMatrix();
}

Eigen::Matrix3d ViveHandBridge::mapHandRotationDeltaToRobot(const Eigen::Matrix3d & delta,
                                                            const Eigen::Matrix3d & sideCorrection,
                                                            bool leftHand) const
{
  Eigen::Matrix3d viveToRobot;
  // 手柄姿态也需要用同一套坐标变换映射到机器人手部任务坐标。
  viveToRobot << 0, 0, -1, -1, 0, 0, 0, 1, 0;
  // 在复位模式下，现场观察到两个手腕的上下翻转方向同时反了：
  // 操作者手心向上时机器人手心向下。这里允许把相对姿态增量取逆，
  // 保留成配置项，方便之后如果别的轴不合适可以一行切回。
  const Eigen::Matrix3d correctedDelta = invertHandOrientationDelta_ ? delta.transpose() : delta;
  Eigen::Matrix3d mapped = viveToRobot * correctedDelta * viveToRobot.transpose();

  Eigen::Matrix3d palmCorrection;
  // 根据现场观察，手掌法向的前后/上下轴差了约 90 度：
  // 手心向下会变成机器人手心向后，手心向上会变成机器人手心向前。
  // 这里用相对旋转的共轭校正轴定义，保持零点姿态本身不跳变。
  palmCorrection << 0, 0, -1, 0, 1, 0, 1, 0, 0;
  Eigen::Matrix3d result = palmCorrection * mapped * palmCorrection.transpose();
  const int handRotationAxisMode = leftHand ? leftHandRotationAxisMode_ : rightHandRotationAxisMode_;
  if(handRotationAxisMode != 0)
  {
    // 每只手只允许启用一个轴排列修正，避免多次现场补丁互相抵消。
    // 这里修正的是“相对旋转增量”的坐标轴，不改变复位时的默认手掌朝向。
    Eigen::Matrix3d axisFix = Eigen::Matrix3d::Identity();
    switch(handRotationAxisMode)
    {
      case 1:
        // 现场当前观测：pitch->yaw, yaw->roll, roll->pitch。
        // 反向排列：robot roll<-current yaw, pitch<-current roll, yaw<-current pitch。
        axisFix << 0, 1, 0, 0, 0, 1, 1, 0, 0;
        break;
      case 2:
        // 备选循环方向：robot roll<-current pitch, pitch<-current yaw, yaw<-current roll。
        axisFix << 0, 0, 1, 1, 0, 0, 0, 1, 0;
        break;
      case 3:
        // 只交换 roll/pitch，保留 yaw。
        // 现场确认轴已经对应，但 pitch/roll 方向相反；因此同时翻转这两个轴的方向。
        axisFix << 0, 1, 0, 1, 0, 0, 0, 0, 1;
        break;
      case 4:
        // 只交换 pitch/yaw，保留 roll。
        axisFix << 1, 0, 0, 0, 0, 1, 0, 1, 0;
        break;
      case 5:
        // 只交换 roll/yaw，保留 pitch。
        axisFix << 0, 0, 1, 0, 1, 0, 1, 0, 0;
        break;
      default:
        break;
    }
    result = axisFix * result * axisFix.transpose();
    if(leftHand && handRotationAxisMode == 3)
    {
      // 左手现场确认轴已正确，但 yaw/pitch 方向相反，roll 正常。
      // 因此只翻转 pitch/yaw，不改变 roll。
      const Eigen::Matrix3d yawPitchSignFix = Eigen::DiagonalMatrix<double, 3>(1.0, -1.0, -1.0);
      result = yawPitchSignFix * result * yawPitchSignFix.transpose();
    }
    if(!leftHand && handRotationAxisMode == 3)
    {
      const Eigen::Matrix3d pitchRollSignFix = Eigen::DiagonalMatrix<double, 3>(-1.0, -1.0, 1.0);
      result = pitchRollSignFix * result * pitchRollSignFix.transpose();
      // 现场确认 pitch 已经正确，yaw 和 roll 的方向仍然相反。
      // 这里只翻转 yaw/roll，保持 pitch 不变。
      const Eigen::Matrix3d yawRollSignFix = Eigen::DiagonalMatrix<double, 3>(1.0, -1.0, 1.0);
      result = yawRollSignFix * result * yawRollSignFix.transpose();
    }
  }
  // 左右手实际握持手柄时，手柄本体坐标到机器人手掌坐标还差一个固定偏置。
  // 这个偏置放在 YAML 里，便于现场根据“手心方向”继续微调。
  return sideCorrection * result;
}

Eigen::Matrix3d ViveHandBridge::mapArmRotationDeltaToRobot(const Eigen::Matrix3d & delta) const
{
  Eigen::Matrix3d viveToRobot;
  // 肘部 tracker 驱动的是大臂 retargeting task。
  // 复位模式下腋下开合方向应和人体一致；如果现场绑法导致趋势反了，
  // 可以在 YAML 里打开 invert_arm_orientation_delta。
  viveToRobot << 0, 0, -1, -1, 0, 0, 0, 1, 0;
  const Eigen::Matrix3d correctedDelta = invertArmOrientationDelta_ ? delta.transpose() : delta;
  Eigen::Matrix3d mapped = viveToRobot * correctedDelta * viveToRobot.transpose();
  // arm tracker 的腋下开合和扩胸已经基本符合直觉，但现场观察到前举/后摆轴符号相反。
  // 这里转成旋转向量后只按配置翻转指定分量，避免整体取逆破坏已经正确的轴。
  Eigen::Vector3d rotvec = rotationVectorFromMatrix(mapped);
  rotvec = armRotationSignFix_.cwiseProduct(rotvec);
  return matrixFromRotationVector(rotvec);
}

void ViveHandBridge::setZero(mc_control::fsm::Controller &)
{
  if(useWaistReference_ && !waist_.hasData)
  {
    mc_rtc::log::warning("[{}] Cannot zero Vive input: waist tracker is required as reference but has no data", name());
    return;
  }

  auto zeroTracker = [this](TrackerState & tracker, const std::string & label, bool useWaistFrame) {
    if(!tracker.hasData)
    {
      mc_rtc::log::warning("[{}] Cannot zero {}, no tracker data", name(), label);
      return;
    }
    // 肘部/腰部 tracker 的零点用于后续姿态相对量，避免直接使用绝对 SteamVR 坐标。
    tracker.zeroPosition = trackerPosition(tracker.latest);
    tracker.zeroRotation = useWaistFrame ? relativeTrackerRotation(tracker) : trackerRotation(tracker.latest);
    if(tracker.task)
    {
      tracker.zeroRobot = tracker.task->target();
    }
    tracker.zeroed = true;
    mc_rtc::log::success("[{}] Zeroed {} tracker", name(), label);
  };
  zeroTracker(waist_, "waist", false);

  auto zeroHand = [this](HandState & hand, const std::string & label) {
    if(!hand.hasData || !hand.task)
    {
      mc_rtc::log::warning("[{}] Cannot zero {}, data {}, task {}", name(), label, hand.hasData,
                           static_cast<bool>(hand.task));
      return;
    }
    // 零点同时记录腰部坐标下的 Vive 位姿和当前机器人任务目标，之后所有控制都作为相对运动叠加。
    hand.zeroVive = relativeHandPosition(hand);
    hand.zeroRotation = relativeHandRotation(hand);
    hand.zeroRobot = hand.task->target();
    hand.zeroed = true;
    mc_rtc::log::success("[{}] Zeroed {} hand", name(), label);
  };
  if(leftEnabled())
  {
    zeroHand(left_, "left");
    zeroTracker(leftArm_, "left arm", true);
  }
  if(rightEnabled())
  {
    zeroHand(right_, "right");
    zeroTracker(rightArm_, "right arm", true);
  }
  left_.previousTargetValid = false;
  right_.previousTargetValid = false;
  leftArm_.previousTargetValid = false;
  rightArm_.previousTargetValid = false;
}

void ViveHandBridge::updateHand(mc_control::fsm::Controller & ctl, HandState & hand)
{
  if(!hand.hasData || !hand.task)
  {
    return;
  }
  {
    // 输入超时：手柄（以及 direct 模式下的腰部 tracker）超过 input_stale_timeout 没有有效位姿时，
    // 冻结当前目标并清零速度前馈；数据恢复后由下面的目标限速平滑追上，不会跳变。
    const bool stale = inputIsStale(hand.lastValidReceiveTime)
                       || (directWaistControl_ && useWaistReference_ && inputIsStale(waist_.lastValidReceiveTime));
    const char * side = &hand == &left_ ? "left" : "right";
    if(stale != hand.inputStale)
    {
      hand.inputStale = stale;
      if(stale) { mc_rtc::log::warning("[{}] {} hand input stale: holding target", name(), side); }
      else { mc_rtc::log::info("[{}] {} hand input recovered", name(), side); }
    }
    if(stale)
    {
      // 必须每周期显式写入保持目标：RelativeRetargetting 会在本状态之前写入它自己的旧目标。
      hand.task->target(hand.lastCommandValid ? hand.lastCommand : hand.zeroRobot);
      hand.task->targetVel(sva::MotionVecd::Zero());
      hand.previousTargetValid = false;
      hand.heldTargetVelocity = sva::MotionVecd::Zero();
      return;
    }
  }
  sva::PTransformd target = directWaistControl_ ? hand.task->target() : hand.zeroRobot;
  if(directWaistControl_)
  {
    if(useWaistReference_ && !waist_.hasData)
    {
      return;
    }
    if(!ctl.robot().hasFrame(robotWaistFrame_))
    {
      mc_rtc::log::warning("[{}] Robot waist frame '{}' not found; cannot use direct waist control", name(),
                           robotWaistFrame_);
      return;
    }
    // direct 模式不取第一帧为零点：手柄相对腰部的位置本身就是控制输入。
    // 例如手柄在腰部左侧 10cm，机器人手部目标也会相对 BODY 往对应方向移动 10cm。
    const Eigen::Vector3d relativeToWaist = relativeHandPosition(hand);
    const bool isLeftHand = &hand == &left_;
    Eigen::Vector3d mappedRelative = mapWaistRelativePositionToRobot(relativeToWaist, isLeftHand);
    // waistReferenceOffsetBody_ 表示虚拟人体腰部中心相对实体后腰 tracker 的固定位置。
    // 手相对虚拟腰部的位置为 (手 - tracker) - (虚拟腰部 - tracker)，因此在 BODY 坐标中相减。
    // 该补偿统一作用于左右手，不改变方向矩阵、旋转映射或运动比例。
    mappedRelative -= waistReferenceOffsetBody_;
    if(neutralBodyCalibration_ && wristPivotCompensation_)
    {
      // OpenVR 的 position 位于手柄内部追踪原点；操作者只转手腕时，该原点会绕真实手腕画圆。
      // 离线拟合得到 r_device，使 p_controller + R_controller*r_device 近似固定手腕中心。
      // 这里减去自然下垂姿势下的常量偏移，只保留旋转产生的位置增量：
      //   delta_p = (R_body_hand - I) * r_hand
      // 因此不会改变已经确认的静态位置映射，只抵消翻手腕时的圆弧运动。
      const Eigen::Matrix3d & correction =
          isLeftHand ? leftHandNeutralCorrection_ : rightHandNeutralCorrection_;
      const Eigen::Vector3d & controllerOffset =
          isLeftHand ? leftControllerHandOffset_ : rightControllerHandOffset_;
      const Eigen::Matrix3d bodyDevice = neutralBodyFromWaist_ * relativeHandRotation(hand);
      const Eigen::Matrix3d bodyHand = bodyDevice * correction;
      const Eigen::Vector3d handFrameOffset = correction.transpose() * controllerOffset;
      mappedRelative += (bodyHand - Eigen::Matrix3d::Identity()) * handFrameOffset;
    }
    // BODY 坐标顺序为 [前, 左, 上]。正的 z 偏移等效于把实体 waist tracker 向下移动，
    // 但不会改变 waist tracker 的安装姿态，也不会影响 arm/head 的方向映射。
    mappedRelative += handPositionOffsetBody_;
    if(directWaistMaxDistance_ > 0.0 && mappedRelative.norm() > directWaistMaxDistance_)
    {
      mappedRelative = mappedRelative.normalized() * directWaistMaxDistance_;
    }
    target.translation() = ctl.robot().frame(robotWaistFrame_).position().translation() + mappedRelative;
    if(debugHandMapping_)
    {
      const double t = now();
      if(t - lastHandMappingDebugTime_ > debugHandMappingInterval_)
      {
        lastHandMappingDebugTime_ = t;
        mc_rtc::log::info("[{}] direct waist mapping: side={}, waist_pos=[{:.3f}, {:.3f}, {:.3f}], "
                          "robot_body_rel=[{:.3f}, {:.3f}, {:.3f}]",
                          name(),
                          isLeftHand ? "left" : "right",
                          relativeToWaist.x(),
                          relativeToWaist.y(),
                          relativeToWaist.z(),
                          mappedRelative.x(),
                          mappedRelative.y(),
                          mappedRelative.z());
      }
    }
  }
  else
  {
    if(!hand.zeroed)
    {
      return;
    }
    const Eigen::Vector3d deltaVive = relativeHandPosition(hand) - hand.zeroVive;
    // 传统复位模式：手部位置只应用相对零点的位移，并受 scale/axis_scale/max_step 限制。
    const bool isLeftHand = &hand == &left_;
    const Eigen::Vector3d mappedDelta = mapDeltaToRobot(deltaVive, isLeftHand);
    target.translation() = hand.zeroRobot.translation() + mappedDelta;
    if(debugHandMapping_)
    {
      const double t = now();
      if(t - lastHandMappingDebugTime_ > debugHandMappingInterval_)
      {
        lastHandMappingDebugTime_ = t;
        mc_rtc::log::info("[{}] hand mapping debug: side={}, vive_delta=[{:.3f}, {:.3f}, {:.3f}], "
                          "robot_delta=[{:.3f}, {:.3f}, {:.3f}], left_mode={}",
                          name(),
                          isLeftHand ? "left" : "right",
                          deltaVive.x(),
                          deltaVive.y(),
                          deltaVive.z(),
                          mappedDelta.x(),
                          mappedDelta.y(),
                          mappedDelta.z(),
                          leftPositionHorizontalMode_);
      }
    }
  }
  if(controlHandOrientation_)
  {
    if(directWaistControl_)
    {
      if(neutralBodyCalibration_)
      {
        // 新校准路径：先把设备姿态从 waist tracker 坐标转到人体坐标，
        // 再右乘设备安装修正。自然下垂时结果严格为红前、绿左、蓝上。
        // 这里不再经过旧的轴交换、符号翻转或按键零点逻辑。
        const bool isLeftHand = &hand == &left_;
        const Eigen::Matrix3d & correction =
            isLeftHand ? leftHandNeutralCorrection_ : rightHandNeutralCorrection_;
        const Eigen::Matrix3d bodyDevice = neutralBodyFromWaist_ * relativeHandRotation(hand);
        // The neutral correction maps the physical controller mounting to an
        // anatomical hand frame. The additional R/P/Y correction is normally
        // identity; a MuJoCo-only GUI may tune it to identify a fixed robot
        // hand/end-effector frame mismatch (for example an apparent 90 deg
        // LEAP Hand offset).
        const Eigen::Matrix3d & orientationCorrection =
            isLeftHand ? leftHandOrientationCorrection_ : rightHandOrientationCorrection_;
        const Eigen::Matrix3d bodyHand = bodyDevice * correction * orientationCorrection;
        // OpenVR 的 pose_matrix 表示设备坐标轴在参考坐标中的主动旋转，
        // sva::PTransformd::rotation() 使用相反的坐标变换约定，因此写入任务目标前需要转置。
        // 自然下垂时 bodyHand=I，不受影响；运动后的旋转方向由此与人体保持一致。
        target.rotation() = bodyHand.transpose() * ctl.robot().frame(robotWaistFrame_).position().rotation();
      }
      else
      {
        // direct 模式下，手柄相对腰部的姿态直接映射到机器人身体坐标。
        const Eigen::Matrix3d & sideCorrection =
            (&hand == &left_) ? leftHandOrientationCorrection_ : rightHandOrientationCorrection_;
        // direct 模式下不再使用“按键零点”。位置由 waist-relative 绝对位置决定；
        // 姿态则先通过旧的手柄轴映射得到目标，再用一个固定轴修正把显示轴对齐成
        // 红=前、绿=左、蓝=上。这个修正只改变坐标轴方向，不改变手的位置。
        Eigen::Matrix3d directAxisFix = Eigen::Matrix3d::Identity();
        if(directHandRotationAxisMode_ == 1)
        {
          // direct 模式最终层轴修正：输入 yaw 表现成 roll、输入 roll 表现成 yaw 时，
          // 交换 roll/yaw，保持 pitch 不变。
          directAxisFix << 0, 0, 1, 0, 1, 0, 1, 0, 0;
        }
        const Eigen::Matrix3d directSignFix = directHandRotationSignFix_.asDiagonal();
        const Eigen::Matrix3d mappedRotation =
            mapHandRotationDeltaToRobot(relativeHandRotation(hand), sideCorrection, &hand == &left_);
        target.rotation() = directHandOrientationAxisFix_ * directSignFix * directAxisFix * mappedRotation
                            * directAxisFix.transpose() * directSignFix.transpose()
                            * ctl.robot().frame(robotWaistFrame_).position().rotation();
      }
    }
    else
    {
      // 传统复位模式下，姿态仍使用相对零点的旋转。
      const Eigen::Matrix3d deltaRotation = relativeHandRotation(hand) * hand.zeroRotation.transpose();
      const Eigen::Matrix3d & sideCorrection =
          (&hand == &left_) ? leftHandOrientationCorrection_ : rightHandOrientationCorrection_;
      target.rotation() = mapHandRotationDeltaToRobot(deltaRotation, sideCorrection, &hand == &left_) * hand.zeroRobot.rotation();
    }
  }
  if(directWaistControl_)
  {
    target = blendFromTrackingHold(hand.zeroRobot, target);
  }
  // 目标限速：VIVE 偶发的位姿跳变变成有限速度的平滑移动；正常手部动作通常不触发。
  target = rateLimitTarget(hand.lastCommandValid ? hand.lastCommand : hand.zeroRobot, target, ctl.timeStep,
                           hand.rateLimitedCycles);
  hand.lastCommand = target;
  hand.lastCommandValid = true;
  hand.task->target(target);
  const auto worldVelocity =
      computeTargetVelocity(hand.previousTarget,
                            hand.previousTargetTime,
                            hand.previousTargetValid,
                            hand.heldTargetVelocity,
                            target,
                            std::max(hand.latestSampleTime,
                                     useWaistReference_ ? waist_.latestSampleTime : 0.0),
                            velocityValidation_ ? &hand.velocityDiagnostics : nullptr);
  const auto commandWorldVelocity = clampFeedforwardVelocity(
      useVelocityFeedforward_ ? feedforwardVelocity(worldVelocity) : sva::MotionVecd::Zero());
  if(velocityValidation_)
  {
    updateVelocityDiagnostics(hand, target, worldVelocity, commandWorldVelocity);
  }
  // TransformTask converts this world spatial velocity with the current controlled hand frame.
  // Keeping the derivative in world avoids orientation-dependent per-axis sign corrections.
  hand.task->targetVel(commandWorldVelocity);
  publishLegacyPoseVelocity(hand.legacyPosePub, hand.legacyVelocityPub, target, worldVelocity);
}

void ViveHandBridge::updateArm(mc_control::fsm::Controller & ctl, TrackerState & tracker)
{
  if(!tracker.hasData || !tracker.task)
  {
    return;
  }
  {
    const bool stale = inputIsStale(tracker.lastValidReceiveTime)
                       || (directWaistControl_ && useWaistReference_ && inputIsStale(waist_.lastValidReceiveTime));
    const char * side = &tracker == &leftArm_ ? "left" : "right";
    if(stale != tracker.inputStale)
    {
      tracker.inputStale = stale;
      if(stale) { mc_rtc::log::warning("[{}] {} arm tracker input stale: holding target", name(), side); }
      else { mc_rtc::log::info("[{}] {} arm tracker input recovered", name(), side); }
    }
    if(stale)
    {
      tracker.task->target(tracker.lastCommandValid ? tracker.lastCommand : tracker.zeroRobot);
      tracker.task->targetVel(sva::MotionVecd::Zero());
      tracker.previousTargetValid = false;
      tracker.heldTargetVelocity = sva::MotionVecd::Zero();
      return;
    }
  }
  sva::PTransformd target = directWaistControl_ ? tracker.task->target() : tracker.zeroRobot;
  if(directWaistControl_)
  {
    if(useWaistReference_ && !waist_.hasData)
    {
      return;
    }
    if(!ctl.robot().hasFrame(robotWaistFrame_))
    {
      return;
    }
    if(neutralBodyCalibration_)
    {
      // arm 与 hand 使用同一个人体坐标基准，但各自保留独立的 tracker 安装修正矩阵。
      const bool isLeftArm = &tracker == &leftArm_;
      const Eigen::Matrix3d & correction = isLeftArm ? leftArmNeutralCorrection_ : rightArmNeutralCorrection_;
      const Eigen::Matrix3d bodyDevice = neutralBodyFromWaist_ * relativeTrackerRotation(tracker);
      const Eigen::Matrix3d bodyArm = bodyDevice * correction;
      target.rotation() = bodyArm.transpose() * ctl.robot().frame(robotWaistFrame_).position().rotation();
    }
    else
    {
      // 旧 direct 模式：保留之前逐轴调试得到的 arm 映射，供随时回退。
      target.rotation() = mapArmRotationDeltaToRobot(relativeTrackerRotation(tracker))
                          * ctl.robot().frame(robotWaistFrame_).position().rotation();
    }
  }
  else
  {
    if(!tracker.zeroed)
    {
      return;
    }
    // 传统复位模式：肘部 tracker 只应用相对零点的姿态变化。
    const Eigen::Matrix3d delta = relativeTrackerRotation(tracker) * tracker.zeroRotation.transpose();
    target.rotation() = mapArmRotationDeltaToRobot(delta) * tracker.zeroRobot.rotation();
  }
  if(directWaistControl_)
  {
    target = blendFromTrackingHold(tracker.zeroRobot, target);
  }
  target = rateLimitTarget(tracker.lastCommandValid ? tracker.lastCommand : tracker.zeroRobot, target, ctl.timeStep,
                           tracker.rateLimitedCycles);
  tracker.lastCommand = target;
  tracker.lastCommandValid = true;
  tracker.task->target(target);
  const auto worldVelocity =
      computeTargetVelocity(tracker.previousTarget,
                            tracker.previousTargetTime,
                            tracker.previousTargetValid,
                            tracker.heldTargetVelocity,
                            target,
                            std::max(tracker.latestSampleTime,
                                     useWaistReference_ ? waist_.latestSampleTime : 0.0));
  auto commandWorldVelocity =
      useVelocityFeedforward_ ? feedforwardVelocity(worldVelocity) : sva::MotionVecd::Zero();
  if(useAngularVelocityFeedforward_)
  {
    // arm 姿态目标已经按 rotvec 做了单轴校正；这里单独修正角速度前馈。
    // 当前现场现象是腋下开合会出现“反向蓄力”，因此只先翻转对应的角速度轴。
    commandWorldVelocity.angular() = armAngularVelocitySignFix_.cwiseProduct(commandWorldVelocity.angular());
  }
  tracker.task->targetVel(clampFeedforwardVelocity(commandWorldVelocity));
  publishLegacyPoseVelocity(tracker.legacyPosePub, tracker.legacyVelocityPub, target, worldVelocity);
}

sva::MotionVecd ViveHandBridge::computeTargetVelocity(sva::PTransformd & previousTarget,
                                                      double & previousTargetTime,
                                                      bool & previousTargetValid,
                                                      sva::MotionVecd & heldTargetVelocity,
                                                      const sva::PTransformd & target,
                                                      double sampleTime,
                                                      HandState::VelocityDiagnostics * diagnostics)
{
  if(diagnostics)
  {
    *diagnostics = HandState::VelocityDiagnostics{};
    diagnostics->targetPositionWorld = target.translation();
  }

  // Vive 输入约 100 Hz，而控制器运行在 500 Hz。只有收到新的 Vive/waist 样本时才做差分，
  // 并在两个样本之间保持结果，避免把阶梯位姿变成“一帧尖峰、四帧为零”的速度命令。
  if(previousTargetValid && sampleTime <= previousTargetTime + 1e-9)
  {
    if(velocitySampleTimeout_ > 0.0 && now() - sampleTime > velocitySampleTimeout_)
    {
      heldTargetVelocity = sva::MotionVecd::Zero();
    }
    if(diagnostics)
    {
      diagnostics->linearWorld = heldTargetVelocity.linear();
      diagnostics->angularWorld = heldTargetVelocity.angular();
    }
    return heldTargetVelocity;
  }

  if(!previousTargetValid || sampleTime <= 0.0 || sampleTime < previousTargetTime)
  {
    previousTarget = target;
    previousTargetTime = sampleTime;
    previousTargetValid = true;
    heldTargetVelocity = sva::MotionVecd::Zero();
    return heldTargetVelocity;
  }

  const double dt = sampleTime - previousTargetTime;
  sva::MotionVecd velocity = sva::transformError(previousTarget, target) / std::max(1e-4, dt);
  if(!velocity.vector().allFinite())
  {
    velocity = sva::MotionVecd::Zero();
  }

  // 轻量低通只作用于速度，不修改已经校准好的目标位置和目标姿态。
  heldTargetVelocity = sva::MotionVecd(
      velocityFilterAlpha_ * velocity.angular() + (1.0 - velocityFilterAlpha_) * heldTargetVelocity.angular(),
      velocityFilterAlpha_ * velocity.linear() + (1.0 - velocityFilterAlpha_) * heldTargetVelocity.linear());
  previousTarget = target;
  previousTargetTime = sampleTime;
  if(diagnostics)
  {
    diagnostics->linearWorld = heldTargetVelocity.linear();
    diagnostics->angularWorld = heldTargetVelocity.angular();
    diagnostics->sampleValid = true;
  }
  return heldTargetVelocity;
}

void ViveHandBridge::updateVelocityDiagnostics(HandState & hand,
                                               const sva::PTransformd & target,
                                               const sva::MotionVecd & worldVelocity,
                                               const sva::MotionVecd & commandWorldVelocity)
{
  auto & diagnostics = hand.velocityDiagnostics;
  diagnostics.targetPositionWorld = target.translation();
  diagnostics.linearWorld = worldVelocity.linear();
  diagnostics.angularWorld = worldVelocity.angular();
  diagnostics.linearCommandWorldRequested = commandWorldVelocity.linear();
  diagnostics.angularCommandWorldRequested = commandWorldVelocity.angular();

  // 这里复刻 TransformTask::targetVel 的内部换算：refVelB(frame.position() * worldVel)。
  // 再用同一个 task frame 反变换回 world，用红色箭头显示真正进入 task 后等效的 world 速度。
  const sva::PTransformd taskPose = hand.task ? hand.task->frame().position() : target;
  const sva::MotionVecd commandLocal = taskPose * commandWorldVelocity;
  diagnostics.linearCommandLocal = commandLocal.linear();
  diagnostics.angularCommandLocal = commandLocal.angular();
  const sva::MotionVecd commandWorldFromTask = taskPose.inv() * commandLocal;
  diagnostics.linearCommandWorldTaskFrame = commandWorldFromTask.linear();
  diagnostics.angularCommandWorldTaskFrame = commandWorldFromTask.angular();

  auto compare = [this](const Eigen::Vector3d & reference,
                        const Eigen::Vector3d & command,
                        double & cosine,
                        double & magnitudeRatio) {
    const double referenceNorm = reference.norm();
    const double commandNorm = command.norm();
    if(referenceNorm < velocityValidationMinSpeed_ || commandNorm < velocityValidationMinSpeed_)
    {
      cosine = 0.0;
      magnitudeRatio = 0.0;
      return false;
    }
    cosine = std::max(-1.0, std::min(1.0, reference.dot(command) / (referenceNorm * commandNorm)));
    magnitudeRatio = commandNorm / referenceNorm;
    return true;
  };

  diagnostics.linearComparisonValid =
      diagnostics.sampleValid
      && compare(diagnostics.linearWorld,
                 diagnostics.linearCommandWorldTaskFrame,
                 diagnostics.linearDirectionCosine,
                 diagnostics.linearMagnitudeRatio);
  diagnostics.angularComparisonValid =
      diagnostics.sampleValid
      && compare(diagnostics.angularWorld,
                 diagnostics.angularCommandWorldTaskFrame,
                 diagnostics.angularDirectionCosine,
                 diagnostics.angularMagnitudeRatio);
}

void ViveHandBridge::setupVelocityValidation(mc_control::fsm::Controller & ctl)
{
  if(!velocityValidation_)
  {
    return;
  }

  mc_rtc::gui::ArrowConfig worldArrow(mc_rtc::gui::Color::Green);
  mc_rtc::gui::ArrowConfig commandArrow(mc_rtc::gui::Color::Red);
  worldArrow.head_diam = commandArrow.head_diam = 0.02;
  worldArrow.head_len = commandArrow.head_len = 0.06;
  worldArrow.shaft_diam = commandArrow.shaft_diam = 0.01;

  auto addGui = [this, &ctl, &worldArrow, &commandArrow](HandState & hand, const std::string & side) {
    auto * handPtr = &hand;
    ctl.gui()->addElement(
        this,
        {"Avatar", "Vive", "Velocity validation", side},
        mc_rtc::gui::Arrow(
            "Linear derivative velW (green)",
            worldArrow,
            [handPtr]() { return handPtr->velocityDiagnostics.targetPositionWorld; },
            [this, handPtr]() -> Eigen::Vector3d {
              const auto & d = handPtr->velocityDiagnostics;
              return (d.targetPositionWorld + velocityValidationArrowScale_ * d.linearWorld).eval();
            }),
        mc_rtc::gui::Arrow(
            "Linear targetVel reconstructed in world (red)",
            commandArrow,
            [handPtr]() { return handPtr->velocityDiagnostics.targetPositionWorld; },
            [this, handPtr]() -> Eigen::Vector3d {
              const auto & d = handPtr->velocityDiagnostics;
              return (d.targetPositionWorld
                      + velocityValidationArrowScale_ * d.linearCommandWorldTaskFrame)
                  .eval();
            }),
        mc_rtc::gui::Label("Direction cosine", [handPtr]() {
          return handPtr->velocityDiagnostics.linearDirectionCosine;
        }),
        mc_rtc::gui::Label("Linear comparison valid", [handPtr]() {
          return handPtr->velocityDiagnostics.linearComparisonValid;
        }),
        mc_rtc::gui::Arrow(
            "Angular derivative velW (green)",
            worldArrow,
            [handPtr]() { return handPtr->velocityDiagnostics.targetPositionWorld; },
            [this, handPtr]() -> Eigen::Vector3d {
              const auto & d = handPtr->velocityDiagnostics;
              return (d.targetPositionWorld + velocityValidationArrowScale_ * d.angularWorld).eval();
            }),
        mc_rtc::gui::Arrow(
            "Angular targetVel reconstructed in world (red)",
            commandArrow,
            [handPtr]() { return handPtr->velocityDiagnostics.targetPositionWorld; },
            [this, handPtr]() -> Eigen::Vector3d {
              const auto & d = handPtr->velocityDiagnostics;
              return (d.targetPositionWorld
                      + velocityValidationArrowScale_ * d.angularCommandWorldTaskFrame)
                  .eval();
            }),
        mc_rtc::gui::Label("Angular direction cosine", [handPtr]() {
          return handPtr->velocityDiagnostics.angularDirectionCosine;
        }),
        mc_rtc::gui::Label("Angular comparison valid", [handPtr]() {
          return handPtr->velocityDiagnostics.angularComparisonValid;
        }));
  };

  addGui(left_, "Left hand");
  addGui(right_, "Right hand");
  addVelocityValidationLogs(ctl, left_, "left");
  addVelocityValidationLogs(ctl, right_, "right");
  mc_rtc::log::success(
      "[{}] Velocity validation enabled: green=pose-derived velW, red=targetVel reconstructed through current task frame",
      name());
}

void ViveHandBridge::addVelocityValidationLogs(mc_control::fsm::Controller & ctl,
                                               HandState & hand,
                                               const std::string & side)
{
  auto * handPtr = &hand;
  const std::string prefix = name() + "_velocity-validation_" + side + "_";

  auto addVector = [this, &ctl, handPtr, &prefix](
                       const std::string & suffix,
                       Eigen::Vector3d HandState::VelocityDiagnostics::* member) {
    const std::string entry = prefix + suffix;
    ctl.logger().addLogEntry(entry, [handPtr, member]() -> const Eigen::Vector3d & {
      return handPtr->velocityDiagnostics.*member;
    });
    velocityValidationLogEntries_.push_back(entry);
  };
  auto addDouble = [this, &ctl, handPtr, &prefix](
                       const std::string & suffix,
                       double HandState::VelocityDiagnostics::* member) {
    const std::string entry = prefix + suffix;
    ctl.logger().addLogEntry(entry, [handPtr, member]() -> const double & {
      return handPtr->velocityDiagnostics.*member;
    });
    velocityValidationLogEntries_.push_back(entry);
  };
  auto addBool = [this, &ctl, handPtr, &prefix](
                     const std::string & suffix,
                     bool HandState::VelocityDiagnostics::* member) {
    const std::string entry = prefix + suffix;
    ctl.logger().addLogEntry(entry, [handPtr, member]() -> const bool & {
      return handPtr->velocityDiagnostics.*member;
    });
    velocityValidationLogEntries_.push_back(entry);
  };

  addVector("target-position-world", &HandState::VelocityDiagnostics::targetPositionWorld);
  addVector("linear-world", &HandState::VelocityDiagnostics::linearWorld);
  addVector("linear-command-world-requested", &HandState::VelocityDiagnostics::linearCommandWorldRequested);
  addVector("linear-command-local", &HandState::VelocityDiagnostics::linearCommandLocal);
  addVector("linear-command-world-task-frame",
            &HandState::VelocityDiagnostics::linearCommandWorldTaskFrame);
  addDouble("linear-direction-cosine", &HandState::VelocityDiagnostics::linearDirectionCosine);
  addDouble("linear-magnitude-ratio", &HandState::VelocityDiagnostics::linearMagnitudeRatio);
  addBool("linear-comparison-valid", &HandState::VelocityDiagnostics::linearComparisonValid);

  addVector("angular-world", &HandState::VelocityDiagnostics::angularWorld);
  addVector("angular-command-world-requested", &HandState::VelocityDiagnostics::angularCommandWorldRequested);
  addVector("angular-command-local", &HandState::VelocityDiagnostics::angularCommandLocal);
  addVector("angular-command-world-task-frame",
            &HandState::VelocityDiagnostics::angularCommandWorldTaskFrame);
  addDouble("angular-direction-cosine", &HandState::VelocityDiagnostics::angularDirectionCosine);
  addDouble("angular-magnitude-ratio", &HandState::VelocityDiagnostics::angularMagnitudeRatio);
  addBool("angular-comparison-valid", &HandState::VelocityDiagnostics::angularComparisonValid);
  addBool("sample-valid", &HandState::VelocityDiagnostics::sampleValid);
}

sva::MotionVecd ViveHandBridge::feedforwardVelocity(const sva::MotionVecd & velocity) const
{
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();
  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  if(useAngularVelocityFeedforward_)
  {
    angular = angularVelocityGain_ * velocity.angular();
  }
  if(useLinearVelocityFeedforward_)
  {
    linear = linearVelocityGain_ * velocity.linear();
  }
  return sva::MotionVecd(angular, linear);
}

void ViveHandBridge::publishLegacyPoseVelocity(
    const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & posePub,
    const rclcpp::Publisher<geometry_msgs::msg::AccelStamped>::SharedPtr & velocityPub,
    const sva::PTransformd & target,
    const sva::MotionVecd & velocity)
{
  if(!publishLegacyUnityTopics_ || !posePub || !velocityPub)
  {
    return;
  }
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = node_->now();
  pose.header.frame_id = "world";
  pose.pose.position.x = target.translation().x();
  pose.pose.position.y = target.translation().y();
  pose.pose.position.z = target.translation().z();
  const Eigen::Quaterniond q(target.rotation());
  pose.pose.orientation.x = q.x();
  pose.pose.orientation.y = q.y();
  pose.pose.orientation.z = q.z();
  pose.pose.orientation.w = q.w();
  posePub->publish(pose);

  geometry_msgs::msg::AccelStamped accel;
  accel.header = pose.header;
  // Guillaume 原版接口用 AccelStamped 承载速度量；这里按字段名放 angular/linear。
  accel.accel.angular.x = velocity.angular().x();
  accel.accel.angular.y = velocity.angular().y();
  accel.accel.angular.z = velocity.angular().z();
  accel.accel.linear.x = velocity.linear().x();
  accel.accel.linear.y = velocity.linear().y();
  accel.accel.linear.z = velocity.linear().z();
  velocityPub->publish(accel);
}

void ViveHandBridge::processHardwareTestRequests(mc_control::fsm::Controller & ctl)
{
  if(!hardwareTestAvailable_ || !ctl.robot().hasGripper(rightGripper_))
  {
    hardwareTestArmRequest_.clear();
    hardwareTestDisarmRequested_ = false;
    return;
  }
  auto & gripper = ctl.robot().gripper(rightGripper_);
  if(hardwareTestAvailable_ && right_.gripperReady)
  {
    const auto actual = gripper.curPosition();
    if(actual.size() == leapActualQ_.size()) { leapActualQ_ = actual; }
    // Real measurement for the operator: without robot encoders Gripper::actualQ silently equals the
    // command, so report NaN instead of pretending to measure.
    // Same source as mc_rtc's Gripper::actualQ (protected): the encoder value at the joint's refJointOrder index.
    const auto & encoders = ctl.robot().encoderValues();
    if(leapEncoderIndex_.size() != leapJointNames_.size())
    {
      const auto & order = ctl.robot().refJointOrder();
      leapEncoderIndex_.clear();
      for(const auto & joint : leapJointNames_)
      {
        const auto it = std::find(order.begin(), order.end(), joint);
        leapEncoderIndex_.push_back(it == order.end() ? -1 : static_cast<int>(std::distance(order.begin(), it)));
      }
    }
    leapEncoderQ_.assign(leapJointNames_.size(), std::numeric_limits<double>::quiet_NaN());
    leapEncoderAvailable_ = !encoders.empty();
    for(size_t i = 0; i < leapJointNames_.size(); ++i)
    {
      const int idx = leapEncoderIndex_[i];
      if(idx >= 0 && static_cast<size_t>(idx) < encoders.size()) { leapEncoderQ_[i] = encoders[static_cast<size_t>(idx)]; }
      else { leapEncoderAvailable_ = false; }
    }
  }

  if(hardwareTestDisarmRequested_)
  {
    hardwareTestDisarmRequested_ = false;
    hardwareTestArmRequest_.clear();
    if(hardwareTestArmed_ && leapActualQ_.size() == leapJointNames_.size()) { gripper.setTargetQ(leapActualQ_); }
    disarmHardwareTest("DISARMED - holding the measured hand pose");
    return;
  }

  if(!hardwareTestArmRequest_.empty())
  {
    const std::string requestedSide = hardwareTestArmRequest_;
    hardwareTestArmRequest_.clear();
    if(hardwareTestArmed_)
    {
      hardwareTestStatus_ = "already ARMED; disarm before arming again";
      return;
    }
    if(!hardwareTestAvailable_)
    {
      hardwareTestStatus_ = "ARM rejected: LEAP tuning is unavailable for this controller";
      mc_rtc::log::warning("[{}] {}", name(), hardwareTestStatus_);
      return;
    }
    if(trackingStarted_)
    {
      hardwareTestStatus_ = "ARM rejected: pause VIVE tracking first";
      mc_rtc::log::warning("[{}] {}", name(), hardwareTestStatus_);
      return;
    }
    if(requestedSide != "right" || !right_.gripperReady || !ctl.robot().hasGripper(rightGripper_))
    {
      hardwareTestStatus_ = "ARM rejected: right LEAP hand is not ready";
      mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
      return;
    }
    leapActualQ_ = gripper.curPosition();
    if(leapActualQ_.size() != leapJointNames_.size())
    {
      hardwareTestStatus_ = "ARM rejected: actual LEAP joint vector has the wrong size";
      mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
      return;
    }
    leapEditorQ_ = leapActualQ_;
    leapCapturedQ_ = leapActualQ_;
    leapCommandQ_ = leapActualQ_;
    leapApplyFromQ_ = leapActualQ_;
    leapApplyToQ_ = leapActualQ_;
    for(size_t group = 0; group < leapQuickLowQ_.size(); ++group)
    {
      leapQuickLowQ_[group] = leapActualQ_;
      leapQuickHighQ_[group] = leapActualQ_;
      leapQuickPercent_[group] = 0.0;
    }
    hardwareTestSide_ = "right";
    hardwareTestArmed_ = true;
    hardwareTestCommandActive_ = false;
    hardwareTestApplying_ = false;
    leapSequenceActive_ = false;
    leapSequenceStage_ = 0;
    hardwareTestApplyProgress_ = 0.0;
    leapActiveCandidate_ = "custom/current";
    hardwareTestStatus_ = "ARMED; sliders edit only. Use APPLY SLOWLY to move";
    recordHardwareTestEvent("right LEAP editor armed from measured pose");
  }

  auto rejectIfDisarmed = [this](const std::string & action)
  {
    if(hardwareTestArmed_) { return false; }
    hardwareTestStatus_ = action + " ignored while DISARMED";
    return true;
  };

  if(hardwareTestCaptureRequested_)
  {
    hardwareTestCaptureRequested_ = false;
    if(!rejectIfDisarmed("CAPTURE"))
    {
      leapEditorQ_ = leapActualQ_;
      leapCapturedQ_ = leapActualQ_;
      leapActiveCandidate_ = "captured actual";
      hardwareTestStatus_ = "captured measured pose into editor; no motion commanded";
      recordHardwareTestEvent("captured measured LEAP pose into editor");
    }
  }
  if(hardwareTestRestoreRequested_)
  {
    hardwareTestRestoreRequested_ = false;
    if(!rejectIfDisarmed("RESTORE"))
    {
      leapEditorQ_ = leapCapturedQ_;
      leapActiveCandidate_ = "captured actual";
      hardwareTestStatus_ = "restored captured pose into editor; no motion commanded";
      recordHardwareTestEvent("restored captured LEAP pose into editor");
    }
  }
  if(hardwareTestHoldRequested_)
  {
    hardwareTestHoldRequested_ = false;
    if(!rejectIfDisarmed("HOLD"))
    {
      leapEditorQ_ = leapActualQ_;
      leapCommandQ_ = leapActualQ_;
      hardwareTestApplying_ = false;
      leapSequenceActive_ = false;
      hardwareTestCommandActive_ = true;
      hardwareTestApplyProgress_ = 0.0;
      gripper.setTargetQ(leapCommandQ_);
      leapActiveCandidate_ = "held actual";
      hardwareTestStatus_ = "HOLDING measured hand pose";
      recordHardwareTestEvent("LEAP hold-now command");
    }
  }

  if(leapCandidateSaveRequest_ >= 0)
  {
    const int slot = leapCandidateSaveRequest_;
    leapCandidateSaveRequest_ = -1;
    if(!rejectIfDisarmed("SAVE") && slot < static_cast<int>(leapCandidateQ_.size()))
    {
      leapCandidateQ_[static_cast<size_t>(slot)] = leapEditorQ_;
      leapCandidateValid_[static_cast<size_t>(slot)] = true;
      const std::string label(1, static_cast<char>('A' + slot));
      leapActiveCandidate_ = label;
      std::string text = "[";
      for(size_t i = 0; i < leapEditorQ_.size(); ++i)
      {
        text += fmt::format("{}{:.1f}", i == 0 ? "" : ", ", leapEditorQ_[i] * 180.0 / M_PI);
      }
      text += "]";
      leapCandidateText_[static_cast<size_t>(slot)] = text;
      std::string order;
      for(const auto & joint : leapJointNames_) { order += (order.empty() ? "" : " ") + joint; }
      mc_rtc::log::info("[{}] LEAP candidate {} [deg, slot order {}]: {}", name(), label, order, text);
      hardwareTestStatus_ = "saved editor target to candidate " + label + " (values in log and Candidate page)";
      recordHardwareTestEvent("saved LEAP candidate " + label + " " + text);
    }
  }
  if(leapCandidateLoadRequest_ >= 0)
  {
    const int slot = leapCandidateLoadRequest_;
    leapCandidateLoadRequest_ = -1;
    if(!rejectIfDisarmed("LOAD") && slot < static_cast<int>(leapCandidateQ_.size()))
    {
      const size_t index = static_cast<size_t>(slot);
      const std::string label(1, static_cast<char>('A' + slot));
      if(!leapCandidateValid_[index]) { hardwareTestStatus_ = "candidate " + label + " is empty"; }
      else
      {
        leapEditorQ_ = leapCandidateQ_[index];
        leapActiveCandidate_ = label;
        hardwareTestStatus_ = "loaded candidate " + label + " into editor; no motion commanded";
        recordHardwareTestEvent("loaded LEAP candidate " + label);
      }
    }
  }

  if(leapBuiltinCandidatesLoadRequested_)
  {
    leapBuiltinCandidatesLoadRequested_ = false;
    if(!rejectIfDisarmed("LOAD BUILT-IN ABCD"))
    {
      leapActualQ_ = gripper.curPosition();
      if(leapActualQ_.size() != leapJointNames_.size())
      {
        hardwareTestStatus_ = "built-in ABCD rejected: measured LEAP joint vector has the wrong size";
      }
      else
      {
        const std::array<double, 4> closureStages = {0.25, 0.50, 0.75, 1.00};
        auto triggerEquivalentTarget = [this, &gripper](size_t index, double closure)
        {
          const double normalized = std::clamp(closure, 0.0, 1.0);
          const double opening = std::clamp(openValue_ + normalized * (closedValue_ - openValue_), 0.0, 1.0);
          const double lower = leapJointMinimum_[index];
          const double upper = leapJointMaximum_[index];
          return gripper.reversed() ? upper + opening * (lower - upper) : lower + opening * (upper - lower);
        };

        // Reproduce the same normalized whole-hand path used by the rear Vive trigger.
        // The three ordinary fingers use 25/50/75/100% closure. The thumb follows
        // the same path multiplied by a GUI-adjustable scale so it can be reduced
        // without disturbing the already useful physical finger motion.
        for(size_t stage = 0; stage < leapCandidateQ_.size(); ++stage)
        {
          leapCandidateQ_[stage].resize(leapJointNames_.size());
          for(size_t index = 0; index < leapJointNames_.size(); ++index)
          {
            const bool thumb = index >= 12;
            const double closure = closureStages[stage] * (thumb ? leapBuiltinThumbClosureScale_ : 1.0);
            leapCandidateQ_[stage][index] = triggerEquivalentTarget(index, closure);
          }
        }
        leapCandidateValid_.fill(true);
        leapEditorQ_ = leapCandidateQ_[0];
        leapActiveCandidate_ = "built-in A (trigger-equivalent 25%)";
        hardwareTestStatus_ = "loaded trigger-equivalent A/B/C/D; thumb scale="
                              + std::to_string(static_cast<int>(std::lround(100.0 * leapBuiltinThumbClosureScale_)))
                              + "%; no motion commanded";
        recordHardwareTestEvent("loaded trigger-equivalent LEAP A/B/C/D candidates");
      }
    }
  }

  if(leapRingCandidatesLoadRequested_)
  {
    leapRingCandidatesLoadRequested_ = false;
    if(!ringAvailable_)
    {
      hardwareTestStatus_ = "ring A/B/C/D rejected: " + ringStatus_;
    }
    else if(!rejectIfDisarmed("LOAD RING ABCD"))
    {
      // Same keyframes and direction table as the ring trigger path, so the slow
      // RViz sequence previews exactly the poses the trigger will command.
      for(size_t stage = 0; stage < leapCandidateQ_.size(); ++stage)
      {
        leapCandidateQ_[stage] = ringModelToCommand(ringKeyframesModel_[stage]);
      }
      leapCandidateValid_.fill(true);
      leapEditorQ_ = leapCandidateQ_[0];
      leapActiveCandidate_ = "ring A (released-trigger pose)";
      hardwareTestStatus_ = "loaded ring A/B/C/D; no motion commanded";
      recordHardwareTestEvent("loaded ring LEAP A/B/C/D candidates");
    }
  }

  if(leapSequenceStartRequested_)
  {
    leapSequenceStartRequested_ = false;
    if(!rejectIfDisarmed("START ABCD"))
    {
      bool candidatesReady = true;
      for(size_t slot = 0; slot < leapCandidateQ_.size(); ++slot)
      {
        candidatesReady = candidatesReady && leapCandidateValid_[slot]
                          && leapCandidateQ_[slot].size() == leapJointNames_.size();
      }
      if(!candidatesReady)
      {
        hardwareTestStatus_ = "ABCD rejected: save valid candidates A, B, C and D first";
        recordHardwareTestEvent("rejected ABCD sequence because one or more candidates are empty");
      }
      else
      {
        leapActualQ_ = gripper.curPosition();
        leapCommandQ_ = leapActualQ_;
        leapSequenceFromQ_ = leapActualQ_;
        leapSequenceToQ_ = leapCandidateQ_[0];
        leapSequenceStage_ = 0;
        leapSequenceStageStartTime_ = now();
        leapSequenceActive_ = true;
        hardwareTestApplying_ = true;
        hardwareTestCommandActive_ = true;
        hardwareTestApplyProgress_ = 0.0;
        leapActiveCandidate_ = "ABCD sequence";
        hardwareTestStatus_ = "ABCD running: measured pose -> A";
        recordHardwareTestEvent("started LEAP sequence measured pose -> A -> B -> C -> D");
      }
    }
  }

  if(hardwareTestApplyRequested_)
  {
    hardwareTestApplyRequested_ = false;
    if(!rejectIfDisarmed("APPLY"))
    {
      leapActualQ_ = gripper.curPosition();
      leapApplyFromQ_ = leapActualQ_;
      leapApplyToQ_ = leapEditorQ_;
      leapCommandQ_ = leapActualQ_;
      hardwareTestApplyStartTime_ = now();
      hardwareTestApplyProgress_ = 0.0;
      hardwareTestApplying_ = true;
      leapSequenceActive_ = false;
      hardwareTestCommandActive_ = true;
      hardwareTestStatus_ = "APPLYING editor target slowly";
      recordHardwareTestEvent("started slow LEAP target application");
    }
  }
}

void ViveHandBridge::updateHardwareTestGripper(mc_control::fsm::Controller & ctl)
{
  if(!hardwareTestAvailable_ || !ctl.robot().hasGripper(rightGripper_)) { return; }
  auto & gripper = ctl.robot().gripper(rightGripper_);
  const auto actual = gripper.curPosition();
  if(actual.size() == leapActualQ_.size()) { leapActualQ_ = actual; }
  if(!hardwareTestArmed_ || !hardwareTestCommandActive_ || trackingStarted_) { return; }
  if(!right_.gripperReady || leapCommandQ_.size() != leapJointNames_.size())
  {
    disarmHardwareTest("automatically disarmed because the right LEAP hand is no longer ready");
    return;
  }

  if(leapSequenceActive_)
  {
    const double duration = leapSequenceStageDurations_[leapSequenceStage_];
    const double ratio = std::clamp((now() - leapSequenceStageStartTime_) / duration, 0.0, 1.0);
    const double smoothRatio = ratio * ratio * (3.0 - 2.0 * ratio);
    hardwareTestApplyProgress_ = (static_cast<double>(leapSequenceStage_) + ratio)
                                 / static_cast<double>(leapSequenceStageDurations_.size());
    for(size_t i = 0; i < leapCommandQ_.size(); ++i)
    {
      leapCommandQ_[i] =
          (1.0 - smoothRatio) * leapSequenceFromQ_[i] + smoothRatio * leapSequenceToQ_[i];
    }
    if(ratio >= 1.0)
    {
      leapCommandQ_ = leapSequenceToQ_;
      if(leapSequenceStage_ + 1 >= leapSequenceStageDurations_.size())
      {
        leapSequenceActive_ = false;
        hardwareTestApplying_ = false;
        hardwareTestApplyProgress_ = 1.0;
        leapEditorQ_ = leapCandidateQ_.back();
        leapActiveCandidate_ = "D";
        hardwareTestStatus_ = "ABCD complete; HOLDING candidate D";
        recordHardwareTestEvent("completed LEAP sequence at candidate D");
      }
      else
      {
        leapSequenceFromQ_ = leapCommandQ_;
        ++leapSequenceStage_;
        leapSequenceToQ_ = leapCandidateQ_[leapSequenceStage_];
        leapSequenceStageStartTime_ = now();
        hardwareTestStatus_ = "ABCD running: " + leapSequenceStageLabel();
        recordHardwareTestEvent("advanced LEAP sequence to " + leapSequenceStageLabel());
      }
    }
  }
  else if(hardwareTestApplying_)
  {
    const double ratio = std::clamp((now() - hardwareTestApplyStartTime_) / hardwareTestApplyDuration_, 0.0, 1.0);
    const double smoothRatio = ratio * ratio * (3.0 - 2.0 * ratio);
    hardwareTestApplyProgress_ = ratio;
    for(size_t i = 0; i < leapCommandQ_.size(); ++i)
    {
      leapCommandQ_[i] = (1.0 - smoothRatio) * leapApplyFromQ_[i] + smoothRatio * leapApplyToQ_[i];
    }
    if(ratio >= 1.0)
    {
      hardwareTestApplying_ = false;
      hardwareTestStatus_ = "target reached; HOLDING applied hand pose";
      recordHardwareTestEvent("completed slow LEAP target application");
    }
  }
  gripper.setTargetQ(leapCommandQ_);
}

void ViveHandBridge::disarmHardwareTest(const std::string & reason)
{
  if(hardwareTestArmed_) { mc_rtc::log::warning("[{}] RViz-only LEAP hardware test disarmed: {}", name(), reason); }
  hardwareTestApplyRequested_ = false;
  hardwareTestHoldRequested_ = false;
  hardwareTestCaptureRequested_ = false;
  hardwareTestRestoreRequested_ = false;
  leapCandidateSaveRequest_ = -1;
  leapCandidateLoadRequest_ = -1;
  leapBuiltinCandidatesLoadRequested_ = false;
  leapRingCandidatesLoadRequested_ = false;
  leapSequenceStartRequested_ = false;
  hardwareTestArmed_ = false;
  hardwareTestCommandActive_ = false;
  hardwareTestApplying_ = false;
  leapSequenceActive_ = false;
  leapSequenceStage_ = 0;
  hardwareTestApplyProgress_ = 0.0;
  hardwareTestSide_ = "none";
  hardwareTestStatus_ = reason;
}

bool ViveHandBridge::initializeLeapHandTuning(mc_control::fsm::Controller & ctl)
{
  const std::vector<std::string> expected = {"R_MCP_1",     "R_PIP_1",     "R_DIP_1",     "R_FINGERTIP_1",
                                             "R_MCP_2",     "R_PIP_2",     "R_DIP_2",     "R_FINGERTIP_2",
                                             "R_MCP_3",     "R_PIP_3",     "R_DIP_3",     "R_FINGERTIP_3",
                                             "R_THUMB_CMC", "R_THUMB_PIP", "R_THUMB_DIP", "R_THUMB_FINGERTIP"};
  if(!right_.gripperReady || !ctl.robot().hasGripper(rightGripper_))
  {
    hardwareTestStatus_ = "unavailable: right LEAP gripper is not ready";
    mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
    return false;
  }
  auto & gripper = ctl.robot().gripper(rightGripper_);
  if(gripper.activeJoints() != expected)
  {
    hardwareTestStatus_ = "unavailable: right LEAP joint order does not match the verified 16-joint model";
    mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
    return false;
  }
  leapJointNames_ = expected;
  leapActualQ_ = gripper.curPosition();
  if(leapActualQ_.size() != leapJointNames_.size())
  {
    hardwareTestStatus_ = "unavailable: right LEAP actual joint vector has the wrong size";
    mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
    return false;
  }
  leapJointMinimum_.clear();
  leapJointMaximum_.clear();
  for(const auto & joint : leapJointNames_)
  {
    if(!ctl.robot().hasJoint(joint))
    {
      hardwareTestStatus_ = "unavailable: robot model is missing " + joint;
      mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
      return false;
    }
    const auto index = ctl.robot().jointIndexByName(joint);
    if(ctl.robot().ql().at(index).empty() || ctl.robot().qu().at(index).empty())
    {
      hardwareTestStatus_ = "unavailable: robot model has no scalar limit for " + joint;
      mc_rtc::log::error("[{}] {}", name(), hardwareTestStatus_);
      return false;
    }
    leapJointMinimum_.push_back(ctl.robot().ql().at(index).front());
    leapJointMaximum_.push_back(ctl.robot().qu().at(index).front());
  }
  leapEditorQ_ = leapActualQ_;
  leapCapturedQ_ = leapActualQ_;
  leapCommandQ_ = leapActualQ_;
  leapApplyFromQ_ = leapActualQ_;
  leapApplyToQ_ = leapActualQ_;
  for(size_t group = 0; group < leapQuickLowQ_.size(); ++group)
  {
    leapQuickLowQ_[group] = leapActualQ_;
    leapQuickHighQ_[group] = leapActualQ_;
  }
  return true;
}

void ViveHandBridge::addLeapHandTuningGui(mc_control::fsm::Controller & ctl)
{
  const std::vector<std::string> root = {"Avatar", "LEAP Grasp Tuning", "Right Hand"};
  ctl.gui()->addElement(
      this, root,
      mc_rtc::gui::Label(
          "Purpose",
          []() { return std::string("RViz-only 16-joint LEAP grasp editor; no SteamVR or trackers required"); }),
      mc_rtc::gui::Label(
          "Safety",
          []() {
            return std::string(
                "Sliders edit targets only. Motion requires APPLY SLOWLY. VIVE start auto-disarms tuning");
          }),
      mc_rtc::gui::Label("Status", [this]() -> const std::string & { return hardwareTestStatus_; }),
      mc_rtc::gui::Label("Last event", [this]() -> const std::string & { return hardwareTestLastEvent_; }),
      mc_rtc::gui::Label("Event sequence", [this]() { return std::to_string(hardwareTestEventSequence_); }),
      mc_rtc::gui::Label("Armed", [this]() { return hardwareTestArmed_; }),
      mc_rtc::gui::Label("Encoder readings", [this]() {
        return std::string(leapEncoderAvailable_ ? "available (joint pages: 'encoder [deg]')"
                                                 : "NOT available - 'encoder [deg]' shows NaN");
      }),
      mc_rtc::gui::Label("Applying", [this]() { return hardwareTestApplying_; }),
      mc_rtc::gui::Label("Apply progress", [this]() { return hardwareTestApplyProgress_; }),
      mc_rtc::gui::Label("Editor source", [this]() -> const std::string & { return leapActiveCandidate_; }),
      mc_rtc::gui::NumberSlider(
          "Slow apply duration [s]", [this]() { return hardwareTestApplyDuration_; },
          [this](double value) { hardwareTestApplyDuration_ = std::clamp(value, 1.0, 15.0); }, 1.0, 15.0),
      mc_rtc::gui::Button("ARM RIGHT HAND EDITOR", [this]() { hardwareTestArmRequest_ = "right"; }),
      mc_rtc::gui::Button("CAPTURE ACTUAL INTO EDITOR", [this]() { hardwareTestCaptureRequested_ = true; }),
      mc_rtc::gui::Button("APPLY EDITOR SLOWLY", [this]() { hardwareTestApplyRequested_ = true; }),
      mc_rtc::gui::Button("HOLD NOW", [this]() { hardwareTestHoldRequested_ = true; }),
      mc_rtc::gui::Button("RESTORE CAPTURED TO EDITOR", [this]() { hardwareTestRestoreRequested_ = true; }),
      mc_rtc::gui::Button("DISARM AND HOLD", [this]() { hardwareTestDisarmRequested_ = true; }));

  for(size_t slot = 0; slot < leapCandidateQ_.size(); ++slot)
  {
    const std::string label(1, static_cast<char>('A' + slot));
    const std::array<std::string, 4> roles = {
        "approach / pre-shape", "initial wrap", "thumb opposition / lock", "final support / power grasp"};
    const std::vector<std::string> category = {"Avatar", "LEAP Grasp Tuning", "Right Hand", "Candidate " + label};
    ctl.gui()->addElement(
        this, category, mc_rtc::gui::Label("Suggested role (not a validated grasp)", [roles, slot]() { return roles[slot]; }),
        mc_rtc::gui::Label("Saved this session", [this, slot]() { return leapCandidateValid_[slot]; }),
        mc_rtc::gui::Label("Saved values [deg, slot order]", [this, slot]() { return leapCandidateText_[slot]; }),
        mc_rtc::gui::Button("SAVE EDITOR AS " + label,
                            [this, slot]() { leapCandidateSaveRequest_ = static_cast<int>(slot); }),
        mc_rtc::gui::Button("LOAD " + label + " INTO EDITOR",
                            [this, slot]() { leapCandidateLoadRequest_ = static_cast<int>(slot); }));
  }

  const std::vector<std::string> sequence = {"Avatar", "LEAP Grasp Tuning", "Right Hand", "ABCD Sequence"};
  ctl.gui()->addElement(
      this, sequence,
      mc_rtc::gui::Label(
          "Meaning",
          []() {
            return std::string(
                "User-defined staged test: measured pose -> A -> B -> C -> D. It is not a paper reproduction");
          }),
      mc_rtc::gui::Label(
          "Built-in candidate set",
          []() {
            return std::string(
                "Copies the physical rear-trigger path: A/B/C/D = 25/50/75/100% closure. "
                "Thumb closure can be scaled independently before loading");
          }),
      mc_rtc::gui::Label("All candidates ready", [this]() {
        return std::all_of(leapCandidateValid_.begin(), leapCandidateValid_.end(), [](bool ready) { return ready; });
      }),
      mc_rtc::gui::Label("Sequence active", [this]() { return leapSequenceActive_; }),
      mc_rtc::gui::Label("Current transition", [this]() { return leapSequenceStageLabel(); }),
      mc_rtc::gui::Label("Overall progress", [this]() { return hardwareTestApplyProgress_; }),
      mc_rtc::gui::NumberSlider(
          "Measured -> A [s]", [this]() { return leapSequenceStageDurations_[0]; },
          [this](double value) { leapSequenceStageDurations_[0] = std::clamp(value, 1.0, 15.0); }, 1.0, 15.0),
      mc_rtc::gui::NumberSlider(
          "A -> B [s]", [this]() { return leapSequenceStageDurations_[1]; },
          [this](double value) { leapSequenceStageDurations_[1] = std::clamp(value, 1.0, 15.0); }, 1.0, 15.0),
      mc_rtc::gui::NumberSlider(
          "B -> C [s]", [this]() { return leapSequenceStageDurations_[2]; },
          [this](double value) { leapSequenceStageDurations_[2] = std::clamp(value, 1.0, 15.0); }, 1.0, 15.0),
      mc_rtc::gui::NumberSlider(
          "C -> D [s]", [this]() { return leapSequenceStageDurations_[3]; },
          [this](double value) { leapSequenceStageDurations_[3] = std::clamp(value, 1.0, 15.0); }, 1.0, 15.0),
      mc_rtc::gui::NumberSlider(
          "Built-in thumb closure scale [%]", [this]() { return 100.0 * leapBuiltinThumbClosureScale_; },
          [this](double value) { leapBuiltinThumbClosureScale_ = std::clamp(value / 100.0, 0.0, 1.0); }, 0.0,
          100.0),
      mc_rtc::gui::Button("LOAD BUILT-IN A/B/C/D FROM ACTUAL (OVERWRITES SLOTS)",
                          [this]() { leapBuiltinCandidatesLoadRequested_ = true; }),
      mc_rtc::gui::Button("START CURRENT -> A -> B -> C -> D",
                          [this]() { leapSequenceStartRequested_ = true; }),
      mc_rtc::gui::Button("STOP SEQUENCE / HOLD NOW", [this]() { hardwareTestHoldRequested_ = true; }));

  const std::array<std::string, 4> groupNames = {"Finger 1", "Finger 2", "Finger 3", "Thumb"};
  for(size_t group = 0; group < groupNames.size(); ++group)
  {
    const std::vector<std::string> category = {"Avatar", "LEAP Grasp Tuning", "Right Hand", groupNames[group]};
    ctl.gui()->addElement(
        this, category,
        mc_rtc::gui::Label("0% endpoint [deg]", [this, group]() { return leapGroupPoseSummary(group, false); }),
        mc_rtc::gui::Label("100% endpoint [deg]", [this, group]() { return leapGroupPoseSummary(group, true); }),
        mc_rtc::gui::NumberSlider(
            "Quick interpolation [%]", [this, group]() { return leapQuickPercent_[group]; },
            [this, group](double value) { applyLeapQuickInterpolation(group, value); }, 0.0, 100.0),
        mc_rtc::gui::Button("SET 0% FROM EDITOR", [this, group]() { setLeapQuickEndpoint(group, false); }),
        mc_rtc::gui::Button("SET 100% FROM EDITOR", [this, group]() { setLeapQuickEndpoint(group, true); }));

    for(size_t local = 0; local < 4; ++local)
    {
      const size_t index = 4 * group + local;
      const std::string & joint = leapJointNames_[index];
      ctl.gui()->addElement(
          this, category,
          mc_rtc::gui::Label(joint + " command [deg]",
                             [this, index]() { return mc_rtc::constants::toDeg(leapActualQ_.at(index)); }),
          mc_rtc::gui::Label(joint + " encoder [deg]",
                             [this, index]() {
                               return index < leapEncoderQ_.size() ? mc_rtc::constants::toDeg(leapEncoderQ_[index])
                                                                   : std::numeric_limits<double>::quiet_NaN();
                             }),
          mc_rtc::gui::NumberSlider(
              joint + " target [deg]", [this, index]() { return mc_rtc::constants::toDeg(leapEditorQ_.at(index)); },
              [this, index](double value)
              {
                if(!hardwareTestArmed_)
                {
                  hardwareTestStatus_ = "joint edit ignored while DISARMED";
                  return;
                }
                leapEditorQ_[index] =
                    std::clamp(mc_rtc::constants::toRad(value), leapJointMinimum_[index], leapJointMaximum_[index]);
                leapActiveCandidate_ = "custom";
                hardwareTestStatus_ = "editor changed; no motion until APPLY SLOWLY";
              },
              mc_rtc::constants::toDeg(leapJointMinimum_[index]), mc_rtc::constants::toDeg(leapJointMaximum_[index])));
    }
  }
}

void ViveHandBridge::addLeapHandTuningLogs(mc_control::fsm::Controller & ctl)
{
  const std::string prefix = name() + "_leap-tuning_";
  ctl.logger().addLogEntry(prefix + "armed", this, [this]() { return hardwareTestArmed_; });
  ctl.logger().addLogEntry(prefix + "applying", this, [this]() { return hardwareTestApplying_; });
  ctl.logger().addLogEntry(prefix + "apply-progress", this, [this]() { return hardwareTestApplyProgress_; });
  ctl.logger().addLogEntry(prefix + "apply-duration-s", this, [this]() { return hardwareTestApplyDuration_; });
  ctl.logger().addLogEntry(prefix + "event-sequence", this, [this]() { return hardwareTestEventSequence_; });
  ctl.logger().addLogEntry(prefix + "last-event", this,
                           [this]() -> const std::string & { return hardwareTestLastEvent_; });
  ctl.logger().addLogEntry(prefix + "editor-source", this,
                           [this]() -> const std::string & { return leapActiveCandidate_; });
  ctl.logger().addLogEntry(prefix + "abcd-active", this, [this]() { return leapSequenceActive_; });
  ctl.logger().addLogEntry(prefix + "abcd-stage", this,
                           [this]() { return static_cast<unsigned int>(leapSequenceStage_); });
  ctl.logger().addLogEntry(prefix + "abcd-transition", this, [this]() { return leapSequenceStageLabel(); });
  for(size_t stage = 0; stage < leapSequenceStageDurations_.size(); ++stage)
  {
    ctl.logger().addLogEntry(prefix + "abcd-duration-" + std::to_string(stage) + "-s", this,
                             [this, stage]() { return leapSequenceStageDurations_[stage]; });
  }
  for(size_t group = 0; group < leapQuickPercent_.size(); ++group)
  {
    ctl.logger().addLogEntry(prefix + "quick-percent-" + std::to_string(group + 1), this,
                             [this, group]() { return leapQuickPercent_[group]; });
  }
  for(size_t index = 0; index < leapJointNames_.size(); ++index)
  {
    const std::string key = prefix + leapJointNames_[index];
    // "-actual-rad" is kept for log compatibility; it is the gripper command, not a measurement.
    ctl.logger().addLogEntry(key + "-actual-rad", this, [this, index]() { return leapActualQ_[index]; });
    ctl.logger().addLogEntry(key + "-encoder-rad", this, [this, index]() {
      return index < leapEncoderQ_.size() ? leapEncoderQ_[index] : std::numeric_limits<double>::quiet_NaN();
    });
    ctl.logger().addLogEntry(key + "-editor-rad", this, [this, index]() { return leapEditorQ_[index]; });
    ctl.logger().addLogEntry(key + "-command-rad", this, [this, index]() { return leapCommandQ_[index]; });
  }
}

void ViveHandBridge::setLeapQuickEndpoint(size_t group, bool high)
{
  if(!hardwareTestArmed_ || group >= leapQuickLowQ_.size())
  {
    hardwareTestStatus_ = "quick endpoint edit ignored while DISARMED";
    return;
  }
  (high ? leapQuickHighQ_[group] : leapQuickLowQ_[group]) = leapEditorQ_;
  hardwareTestStatus_ =
      std::string("saved ") + (high ? "100%" : "0%") + " endpoint for finger group; no motion commanded";
  recordHardwareTestEvent(std::string("saved LEAP quick ") + (high ? "100%" : "0%") + " endpoint for group "
                          + std::to_string(group + 1));
}

void ViveHandBridge::applyLeapQuickInterpolation(size_t group, double percent)
{
  if(!hardwareTestArmed_ || group >= leapQuickPercent_.size())
  {
    hardwareTestStatus_ = "quick interpolation ignored while DISARMED";
    return;
  }
  leapQuickPercent_[group] = std::clamp(percent, 0.0, 100.0);
  const double ratio = leapQuickPercent_[group] / 100.0;
  for(size_t local = 0; local < 4; ++local)
  {
    const size_t index = 4 * group + local;
    leapEditorQ_[index] = (1.0 - ratio) * leapQuickLowQ_[group][index] + ratio * leapQuickHighQ_[group][index];
  }
  leapActiveCandidate_ = "custom quick interpolation";
  hardwareTestStatus_ = "quick target changed; no motion until APPLY SLOWLY";
}

std::string ViveHandBridge::leapGroupPoseSummary(size_t group, bool high) const
{
  if(group >= leapQuickLowQ_.size()) { return "n/a"; }
  const auto & pose = high ? leapQuickHighQ_[group] : leapQuickLowQ_[group];
  if(pose.size() != leapJointNames_.size()) { return "n/a"; }
  std::ostringstream out;
  out << std::fixed << std::setprecision(1);
  for(size_t local = 0; local < 4; ++local)
  {
    if(local > 0) { out << ", "; }
    out << mc_rtc::constants::toDeg(pose[4 * group + local]);
  }
  return out.str();
}

std::string ViveHandBridge::leapSequenceStageLabel() const
{
  if(!leapSequenceActive_) { return "idle"; }
  static const std::array<std::string, 4> transitions = {"measured pose -> A", "A -> B", "B -> C", "C -> D"};
  if(leapSequenceStage_ >= transitions.size()) { return "invalid"; }
  return transitions[leapSequenceStage_];
}

void ViveHandBridge::recordHardwareTestEvent(const std::string & event)
{
  hardwareTestLastEvent_ = event;
  ++hardwareTestEventSequence_;
  mc_rtc::log::info("[{}] LEAP/arm tuning event {}: {}", name(), hardwareTestEventSequence_, event);
}

bool ViveHandBridge::initializeRightArmTuning(mc_control::fsm::Controller & ctl)
{
  rightArmJointNames_ = {"R_SHOULDER_P", "R_SHOULDER_R", "R_SHOULDER_Y", "R_ELBOW_P",
                         "R_ELBOW_Y",    "R_WRIST_R",    "R_WRIST_Y"};
  if(!right_.task || !rightArm_.task || !ctl.getPostureTask(ctl.robot().name()))
  {
    rightArmTestStatus_ = "unavailable: right retargetting or posture task is missing";
    mc_rtc::log::error("[{}] {}", name(), rightArmTestStatus_);
    return false;
  }
  if(rightArmDefaultPose_.size() != rightArmJointNames_.size())
  {
    rightArmTestStatus_ = "unavailable: right_arm_tuning_pose_deg must contain seven values";
    mc_rtc::log::error("[{}] {}", name(), rightArmTestStatus_);
    return false;
  }
  rightArmJointMinimum_.clear();
  rightArmJointMaximum_.clear();
  rightArmActualQ_.clear();
  for(const auto & joint : rightArmJointNames_)
  {
    if(!ctl.robot().hasJoint(joint))
    {
      rightArmTestStatus_ = "unavailable: robot model is missing " + joint;
      mc_rtc::log::error("[{}] {}", name(), rightArmTestStatus_);
      return false;
    }
    const auto index = ctl.robot().jointIndexByName(joint);
    if(ctl.robot().mbc().q.at(index).empty() || ctl.robot().ql().at(index).empty()
       || ctl.robot().qu().at(index).empty())
    {
      rightArmTestStatus_ = "unavailable: robot model has no scalar coordinate for " + joint;
      mc_rtc::log::error("[{}] {}", name(), rightArmTestStatus_);
      return false;
    }
    rightArmActualQ_.push_back(ctl.robot().mbc().q.at(index).front());
    rightArmJointMinimum_.push_back(ctl.robot().ql().at(index).front());
    rightArmJointMaximum_.push_back(ctl.robot().qu().at(index).front());
  }
  for(size_t i = 0; i < rightArmDefaultPose_.size(); ++i)
  {
    rightArmDefaultPose_[i] = std::clamp(rightArmDefaultPose_[i], rightArmJointMinimum_[i], rightArmJointMaximum_[i]);
  }
  rightArmEditorQ_ = rightArmActualQ_;
  rightArmCapturedQ_ = rightArmActualQ_;
  rightArmCommandQ_ = rightArmActualQ_;
  rightArmApplyFromQ_ = rightArmActualQ_;
  rightArmApplyToQ_ = rightArmActualQ_;
  return true;
}

void ViveHandBridge::addRightArmTuningGui(mc_control::fsm::Controller & ctl)
{
  const std::vector<std::string> root = {"Avatar", "LEAP Grasp Tuning", "Right Arm"};
  ctl.gui()->addElement(
      this, root,
      mc_rtc::gui::Label("Purpose", []()
                         { return std::string("Hold a repeatable right-arm test pose while tuning the LEAP hand"); }),
      mc_rtc::gui::Label(
          "Safety",
          []()
          {
            return std::string(
                "Sliders edit targets only. ARM freezes the measured pose. APPLY moves with smooth interpolation");
          }),
      mc_rtc::gui::Label("Status", [this]() -> const std::string & { return rightArmTestStatus_; }),
      mc_rtc::gui::Label("Armed", [this]() { return rightArmTestArmed_; }),
      mc_rtc::gui::Label("Applying", [this]() { return rightArmTestApplying_; }),
      mc_rtc::gui::Label("Apply progress", [this]() { return rightArmTestApplyProgress_; }),
      mc_rtc::gui::NumberSlider(
          "Slow apply duration [s]", [this]() { return rightArmTestApplyDuration_; },
          [this](double value) { rightArmTestApplyDuration_ = std::clamp(value, 1.0, 20.0); }, 1.0, 20.0),
      mc_rtc::gui::Button("ARM RIGHT ARM EDITOR", [this]() { rightArmTestArmRequested_ = true; }),
      mc_rtc::gui::Button("CAPTURE ACTUAL INTO EDITOR", [this]() { rightArmTestCaptureRequested_ = true; }),
      mc_rtc::gui::Button("LOAD DEFAULT FRONT POSE", [this]() { rightArmTestLoadDefaultRequested_ = true; }),
      mc_rtc::gui::Button("APPLY EDITOR SLOWLY", [this]() { rightArmTestApplyRequested_ = true; }),
      mc_rtc::gui::Button("HOLD NOW", [this]() { rightArmTestHoldRequested_ = true; }),
      mc_rtc::gui::Button("RESTORE CAPTURED TO EDITOR", [this]() { rightArmTestRestoreRequested_ = true; }),
      mc_rtc::gui::Button("DISARM AND HOLD", [this]() { rightArmTestDisarmRequested_ = true; }));

  for(size_t index = 0; index < rightArmJointNames_.size(); ++index)
  {
    const std::string & joint = rightArmJointNames_[index];
    ctl.gui()->addElement(
        this, root,
        mc_rtc::gui::Label(joint + " actual [deg]",
                           [this, index]() { return mc_rtc::constants::toDeg(rightArmActualQ_.at(index)); }),
        mc_rtc::gui::NumberSlider(
            joint + " target [deg]", [this, index]() { return mc_rtc::constants::toDeg(rightArmEditorQ_.at(index)); },
            [this, index](double value)
            {
              if(!rightArmTestArmed_)
              {
                rightArmTestStatus_ = "joint edit ignored while DISARMED";
                return;
              }
              rightArmEditorQ_[index] = std::clamp(mc_rtc::constants::toRad(value), rightArmJointMinimum_[index],
                                                   rightArmJointMaximum_[index]);
              rightArmTestStatus_ = "editor changed; no motion until APPLY SLOWLY";
            },
            mc_rtc::constants::toDeg(rightArmJointMinimum_[index]),
            mc_rtc::constants::toDeg(rightArmJointMaximum_[index])));
  }
}

void ViveHandBridge::addRightArmTuningLogs(mc_control::fsm::Controller & ctl)
{
  const std::string prefix = name() + "_right-arm-tuning_";
  ctl.logger().addLogEntry(prefix + "armed", this, [this]() { return rightArmTestArmed_; });
  ctl.logger().addLogEntry(prefix + "applying", this, [this]() { return rightArmTestApplying_; });
  ctl.logger().addLogEntry(prefix + "apply-progress", this, [this]() { return rightArmTestApplyProgress_; });
  ctl.logger().addLogEntry(prefix + "apply-duration-s", this, [this]() { return rightArmTestApplyDuration_; });
  for(size_t index = 0; index < rightArmJointNames_.size(); ++index)
  {
    const std::string key = prefix + rightArmJointNames_[index];
    ctl.logger().addLogEntry(key + "-actual-rad", this, [this, index]() { return rightArmActualQ_[index]; });
    ctl.logger().addLogEntry(key + "-editor-rad", this, [this, index]() { return rightArmEditorQ_[index]; });
    ctl.logger().addLogEntry(key + "-command-rad", this, [this, index]() { return rightArmCommandQ_[index]; });
  }
}

void ViveHandBridge::processRightArmTestRequests(mc_control::fsm::Controller & ctl)
{
  auto updateActual = [this, &ctl]()
  {
    for(size_t i = 0; i < rightArmJointNames_.size(); ++i)
    {
      const auto index = ctl.robot().jointIndexByName(rightArmJointNames_[i]);
      rightArmActualQ_[i] = ctl.robot().mbc().q.at(index).front();
    }
  };
  if(rightArmTestAvailable_) { updateActual(); }

  if(rightArmTestDisarmRequested_)
  {
    rightArmTestDisarmRequested_ = false;
    disarmRightArmTest(ctl, "DISARMED - holding the measured right-arm pose");
    return;
  }
  if(rightArmTestArmRequested_)
  {
    rightArmTestArmRequested_ = false;
    if(rightArmTestArmed_)
    {
      rightArmTestStatus_ = "already ARMED; disarm before arming again";
      return;
    }
    if(!rightArmTestAvailable_ || trackingStarted_ || !right_.task || !rightArm_.task)
    {
      rightArmTestStatus_ = trackingStarted_ ? "ARM rejected: pause VIVE tracking first"
                                             : "ARM rejected: right-arm tasks are unavailable";
      mc_rtc::log::warning("[{}] {}", name(), rightArmTestStatus_);
      return;
    }
    auto posture = ctl.getPostureTask(ctl.robot().name());
    if(!posture)
    {
      rightArmTestStatus_ = "ARM rejected: posture task is unavailable";
      return;
    }
    updateActual();
    rightArmEditorQ_ = rightArmActualQ_;
    rightArmCapturedQ_ = rightArmActualQ_;
    rightArmCommandQ_ = rightArmActualQ_;
    rightArmApplyFromQ_ = rightArmActualQ_;
    rightArmApplyToQ_ = rightArmActualQ_;
    rightHandTaskWeightBeforeTest_ = right_.task->weight();
    rightArmTaskWeightBeforeTest_ = rightArm_.task->weight();
    right_.task->weight(0.0);
    rightArm_.task->weight(0.0);
    if(rightShoulderOverrideTask_)
    {
      rightShoulderOverrideWeightBeforeTest_ = rightShoulderOverrideTask_->weight();
      rightShoulderOverrideTask_->weight(0.0);
    }
    std::map<std::string, std::vector<double>> targets;
    for(size_t i = 0; i < rightArmJointNames_.size(); ++i) { targets[rightArmJointNames_[i]] = {rightArmActualQ_[i]}; }
    posture->target(targets);
    rightArmTestArmed_ = true;
    rightArmTestCommandActive_ = true;
    rightArmTestApplying_ = false;
    rightArmTestApplyProgress_ = 0.0;
    rightArmTestStatus_ = "ARMED and holding measured pose; sliders edit only";
    recordHardwareTestEvent("right arm editor armed from measured pose");
  }

  auto rejectIfDisarmed = [this](const std::string & action)
  {
    if(rightArmTestArmed_) { return false; }
    rightArmTestStatus_ = action + " ignored while DISARMED";
    return true;
  };
  if(rightArmTestCaptureRequested_)
  {
    rightArmTestCaptureRequested_ = false;
    if(!rejectIfDisarmed("CAPTURE"))
    {
      updateActual();
      rightArmEditorQ_ = rightArmActualQ_;
      rightArmCapturedQ_ = rightArmActualQ_;
      rightArmTestStatus_ = "captured measured arm pose into editor; no motion commanded";
      recordHardwareTestEvent("captured measured right-arm pose into editor");
    }
  }
  if(rightArmTestRestoreRequested_)
  {
    rightArmTestRestoreRequested_ = false;
    if(!rejectIfDisarmed("RESTORE"))
    {
      rightArmEditorQ_ = rightArmCapturedQ_;
      rightArmTestStatus_ = "restored captured arm pose into editor; no motion commanded";
      recordHardwareTestEvent("restored captured right-arm pose into editor");
    }
  }
  if(rightArmTestLoadDefaultRequested_)
  {
    rightArmTestLoadDefaultRequested_ = false;
    if(!rejectIfDisarmed("LOAD DEFAULT"))
    {
      rightArmEditorQ_ = rightArmDefaultPose_;
      rightArmTestStatus_ = "loaded default front pose into editor; no motion commanded";
      recordHardwareTestEvent("loaded default right-arm front pose into editor");
    }
  }
  if(rightArmTestHoldRequested_)
  {
    rightArmTestHoldRequested_ = false;
    if(!rejectIfDisarmed("HOLD"))
    {
      updateActual();
      rightArmEditorQ_ = rightArmActualQ_;
      rightArmCommandQ_ = rightArmActualQ_;
      rightArmTestApplying_ = false;
      rightArmTestCommandActive_ = true;
      rightArmTestApplyProgress_ = 0.0;
      rightArmTestStatus_ = "HOLDING measured right-arm pose";
      recordHardwareTestEvent("right-arm hold-now command");
    }
  }
  if(rightArmTestApplyRequested_)
  {
    rightArmTestApplyRequested_ = false;
    if(!rejectIfDisarmed("APPLY"))
    {
      updateActual();
      rightArmApplyFromQ_ = rightArmActualQ_;
      rightArmApplyToQ_ = rightArmEditorQ_;
      rightArmCommandQ_ = rightArmActualQ_;
      rightArmTestApplyStartTime_ = now();
      rightArmTestApplyProgress_ = 0.0;
      rightArmTestApplying_ = true;
      rightArmTestCommandActive_ = true;
      rightArmTestStatus_ = "APPLYING right-arm editor target slowly";
      recordHardwareTestEvent("started slow right-arm target application");
    }
  }
}

void ViveHandBridge::updateRightArmTest(mc_control::fsm::Controller & ctl)
{
  if(!rightArmTestAvailable_) { return; }
  for(size_t i = 0; i < rightArmJointNames_.size(); ++i)
  {
    const auto index = ctl.robot().jointIndexByName(rightArmJointNames_[i]);
    rightArmActualQ_[i] = ctl.robot().mbc().q.at(index).front();
  }
  if(!rightArmTestArmed_ || !rightArmTestCommandActive_ || trackingStarted_) { return; }
  if(rightArmTestApplying_)
  {
    const double ratio = std::clamp((now() - rightArmTestApplyStartTime_) / rightArmTestApplyDuration_, 0.0, 1.0);
    const double smoothRatio = ratio * ratio * (3.0 - 2.0 * ratio);
    rightArmTestApplyProgress_ = ratio;
    for(size_t i = 0; i < rightArmCommandQ_.size(); ++i)
    {
      rightArmCommandQ_[i] = (1.0 - smoothRatio) * rightArmApplyFromQ_[i] + smoothRatio * rightArmApplyToQ_[i];
    }
    if(ratio >= 1.0)
    {
      rightArmTestApplying_ = false;
      rightArmTestStatus_ = "target reached; HOLDING applied right-arm pose";
      recordHardwareTestEvent("completed slow right-arm target application");
    }
  }
  auto posture = ctl.getPostureTask(ctl.robot().name());
  if(!posture)
  {
    disarmRightArmTest(ctl, "automatically disarmed because posture task disappeared");
    return;
  }
  std::map<std::string, std::vector<double>> targets;
  for(size_t i = 0; i < rightArmJointNames_.size(); ++i) { targets[rightArmJointNames_[i]] = {rightArmCommandQ_[i]}; }
  posture->target(targets);
}

void ViveHandBridge::disarmRightArmTest(mc_control::fsm::Controller & ctl, const std::string & reason)
{
  if(!rightArmTestArmed_)
  {
    rightArmTestStatus_ = reason;
    return;
  }
  for(size_t i = 0; i < rightArmJointNames_.size(); ++i)
  {
    const auto index = ctl.robot().jointIndexByName(rightArmJointNames_[i]);
    rightArmActualQ_[i] = ctl.robot().mbc().q.at(index).front();
  }
  if(auto posture = ctl.getPostureTask(ctl.robot().name()))
  {
    std::map<std::string, std::vector<double>> targets;
    for(size_t i = 0; i < rightArmJointNames_.size(); ++i) { targets[rightArmJointNames_[i]] = {rightArmActualQ_[i]}; }
    posture->target(targets);
  }
  if(right_.task)
  {
    right_.zeroRobot = right_.task->frame().position();
    right_.task->target(right_.zeroRobot);
    right_.task->targetVel(sva::MotionVecd::Zero());
    right_.task->weight(rightHandTaskWeightBeforeTest_);
  }
  if(rightArm_.task)
  {
    rightArm_.zeroRobot = rightArm_.task->frame().position();
    rightArm_.task->target(rightArm_.zeroRobot);
    rightArm_.task->targetVel(sva::MotionVecd::Zero());
    rightArm_.task->weight(rightArmTaskWeightBeforeTest_);
  }
  if(rightShoulderOverrideTask_ && !rightArmActualQ_.empty())
  {
    rightShoulderOverrideTask_->target({{"R_SHOULDER_P", {rightArmActualQ_.front()}}});
    rightShoulderOverrideTask_->weight(rightShoulderOverrideWeightBeforeTest_);
  }
  rightArmEditorQ_ = rightArmActualQ_;
  rightArmCommandQ_ = rightArmActualQ_;
  rightArmTestArmed_ = false;
  rightArmTestCommandActive_ = false;
  rightArmTestApplying_ = false;
  rightArmTestApplyProgress_ = 0.0;
  rightArmTestStatus_ = reason;
  recordHardwareTestEvent("right arm editor disarmed: " + reason);
}

void ViveHandBridge::updateGrippers(mc_control::fsm::Controller & ctl)
{
  if(!controlGrippers_) { return; }
  // toggle_grip 在第一次 grip 上升沿之前不发送目标；analog_trigger 仅在 tracking
  // 已启动时激活。整夹具 opening 由 RobotModule 映射到 Sake2 或 LEAP 的所有主动关节。
  auto update = [&](HandState & hand, const std::string & gripperName)
  {
    if(!hand.hasData || !hand.gripperReady || !hand.gripperCommandActive || !ctl.robot().hasGripper(gripperName))
    {
      // The next ring activation starts again from the measured hand pose.
      hand.ringCommandQ.clear();
      hand.ringProgressInitialized = false;
      hand.contactHold = false;
      hand.contactLagTime = 0.0;
      return;
    }
    auto & gripper = ctl.robot().gripper(gripperName);
    if(&hand == &right_ && gripperControlMode_ == "analog_trigger" && ringPathActive())
    {
      updateRingGripper(ctl, hand, gripper);
      return;
    }
    const double opening = gripperControlMode_ == "analog_trigger" ? analogGripperOpening(hand)
                                                                    : (hand.gripperClosed ? closedValue_ : openValue_);
    if(sakeContactHoldActive()
       && updateSakeContactHold(ctl, hand, gripper, opening, &hand == &right_ ? "right" : "left"))
    {
      return;
    }
    gripper.setTargetOpening(opening);
  };
  if(leftEnabled()) { update(left_, leftGripper_); }
  if(rightEnabled()) { update(right_, rightGripper_); }
  // A contact hold means the fingers stopped on an object: report it so the intent
  // recogniser can mark the grasp without the notify button.
  auto report = [this](HandState & hand, const std::string & side)
  {
    if(hand.contactHold == hand.contactHoldReported) { return; }
    hand.contactHoldReported = hand.contactHold;
    publishGraspEvent(side, hand.contactHold ? "contact_hold" : "contact_release",
                      std::clamp(static_cast<double>(hand.latest.trigger), 0.0, 1.0));
  };
  report(left_, "left");
  report(right_, "right");
}

bool ViveHandBridge::sakeContactHoldActive() const
{
  return sakeContactHoldEnabled_ && controlGrippers_ && gripperProfile_ == "sake2"
         && gripperControlMode_ == "analog_trigger";
}

bool ViveHandBridge::updateSakeContactHold(mc_control::fsm::Controller & ctl,
                                           HandState & hand,
                                           mc_control::Gripper & gripper,
                                           double opening,
                                           const std::string & side)
{
  const auto & active = gripper.activeJoints();
  const auto & encoders = ctl.robot().encoderValues();
  if(active.size() != 1) { return false; }
  if(hand.gripperEncoderIndex == -2)
  {
    const auto & order = ctl.robot().refJointOrder();
    const auto it = std::find(order.begin(), order.end(), active[0]);
    hand.gripperEncoderIndex = it == order.end() ? -1 : static_cast<int>(std::distance(order.begin(), it));
  }
  if(hand.gripperEncoderIndex < 0 || static_cast<size_t>(hand.gripperEncoderIndex) >= encoders.size())
  {
    hand.contactHold = false;
    hand.contactLagTime = 0.0;
    return false;
  }
  const double encQ = encoders[static_cast<size_t>(hand.gripperEncoderIndex)];
  // mc_rtc opening grows with q unless the gripper limits are reversed.
  const double openDirQ = gripper.reversed() ? -1.0 : 1.0;
  if(!hand.gripperRangeResolved)
  {
    // Same scale as mc_control::Gripper: 0 at closeP (lower limit, or upper when reversed), 1 at openP.
    // The control robot keeps the gripper joint as a fixed joint (no limits), so read them from the output
    // robot (canonical model) that mc_rtc builds the Gripper on. Without them the measured opening stays NaN.
    hand.gripperRangeResolved = true;
    const auto & robot = ctl.outputRobot(ctl.robot().name());
    if(robot.hasJoint(active[0]))
    {
      const auto jIdx = static_cast<size_t>(robot.jointIndexByName(active[0]));
      if(jIdx < robot.ql().size() && jIdx < robot.qu().size() && !robot.ql()[jIdx].empty()
         && !robot.qu()[jIdx].empty() && std::isfinite(robot.ql()[jIdx][0]) && std::isfinite(robot.qu()[jIdx][0]))
      {
        hand.gripperCloseQ = gripper.reversed() ? robot.qu()[jIdx][0] : robot.ql()[jIdx][0];
        hand.gripperOpenQ = gripper.reversed() ? robot.ql()[jIdx][0] : robot.qu()[jIdx][0];
      }
    }
    if(std::isnan(hand.gripperCloseQ))
    {
      mc_rtc::log::warning("[{}] {} gripper joint {} has no usable limits; grasp detection disabled", name(), side,
                           active[0]);
    }
    else
    {
      mc_rtc::log::info("[{}] {} gripper {} close q {:.4f}, open q {:.4f}", name(), side, active[0],
                        hand.gripperCloseQ, hand.gripperOpenQ);
    }
  }
  if(!std::isnan(hand.gripperCloseQ) && std::abs(hand.gripperOpenQ - hand.gripperCloseQ) > 1e-9)
  {
    hand.contactMeasuredOpening = (encQ - hand.gripperCloseQ) / (hand.gripperOpenQ - hand.gripperCloseQ);
  }

  if(hand.contactHold)
  {
    // Release only once the trigger asks for a more open hand than the held contact,
    // so the gripper never pushes back into the object while unlatching.
    const auto commanded = gripper.curOpening();
    const double heldOpening = commanded.empty() ? 0.0 : commanded[0];
    if(opening > heldOpening + sakeContactHoldReleaseHysteresis_)
    {
      hand.contactHold = false;
      hand.contactLagTime = 0.0;
      mc_rtc::log::info("[{}] {} gripper contact hold released (trigger opening {:.2f})", name(), side, opening);
      return false;
    }
    gripper.setTargetQ(std::vector<double>{hand.contactHoldQ});
    return true;
  }

  const auto cmd = gripper.curPosition();
  const auto cmdOpening = gripper.curOpening();
  if(cmd.empty() || cmdOpening.empty()) { return false; }
  // Held = the (interpolated) command is at the closed end of the trigger range while the fingers stay
  // open of min_opening, for lag_time s. 2026-12-25 real-robot logs (trigger fully pressed = 0.10):
  // free closes end at 0.086-0.093, a paper cup at 0.118-0.119, a large bottle at 0.131-0.147; the
  // driver may pause a free close at ~0.121 for up to ~1.2 s before it closes fully.
  hand.contactCommandOpening = cmdOpening[0];
  if(std::isnan(hand.contactMeasuredOpening)) { return false; }
  const bool commandClosed = hand.contactCommandOpening <= sakeContactHoldCommandMaxOpening_;
  const bool fingersOpen = hand.contactMeasuredOpening >= sakeContactHoldMeasuredMinOpening_;
  if(commandClosed && fingersOpen)
  {
    hand.contactLagTime += ctl.timeStep;
    if(hand.contactLagTime >= sakeContactHoldLagTime_)
    {
      hand.contactHold = true;
      hand.contactLagTime = 0.0;
      // Squeeze at most squeeze_deg past the contact, and never further closed than the trigger command.
      const double lag = std::max(0.0, (encQ - cmd[0]) * openDirQ);
      const double squeeze = std::min(mc_rtc::constants::toRad(sakeContactHoldSqueezeDeg_), lag);
      hand.contactHoldQ = encQ - openDirQ * squeeze;
      mc_rtc::log::info("[{}] {} gripper contact hold: measured opening {:.3f}, command opening {:.3f}, "
                        "holding {:.1f} deg",
                        name(), side, hand.contactMeasuredOpening, hand.contactCommandOpening,
                        mc_rtc::constants::toDeg(hand.contactHoldQ));
      gripper.setTargetQ(std::vector<double>{hand.contactHoldQ});
      return true;
    }
  }
  else
  {
    hand.contactLagTime = 0.0;
  }
  return false;
}

void ViveHandBridge::publishAdhesionCommand()
{
  if(!controlMujocoAdhesion_ || !adhesionPub_)
  {
    return;
  }
  std_msgs::msg::Float64MultiArray msg;
  // data[0] 是左夹具，data[1] 是右夹具；数值直接对应 MuJoCo adhesion actuator ctrl。
  msg.data = {left_.gripperClosed ? adhesionClosedValue_ : adhesionOpenValue_,
              right_.gripperClosed ? adhesionClosedValue_ : adhesionOpenValue_};
  adhesionPub_->publish(msg);
}

void ViveHandBridge::publishGraspEvent(const std::string & hand,
                                       const std::string & event,
                                       double triggerValue)
{
  if(!graspEventPub_)
  {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = "{\"hand\":\"" + hand + "\",\"event\":\"" + event + "\",\"trigger\":"
             + std::to_string(triggerValue) + ",\"sequence\":" + std::to_string(++graspEventSequence_) + "}";
  graspEventPub_->publish(msg);
  mc_rtc::log::info("[{}] 抓取事件: hand={}, event={}, trigger={:.3f}, sequence={}", name(), hand, event,
                    triggerValue, graspEventSequence_);
}

void ViveHandBridge::updateAnalogGraspState(HandState & hand, const std::string & side)
{
  if(!hand.hasData)
  {
    return;
  }
  const double trigger = std::clamp(static_cast<double>(hand.latest.trigger), 0.0, 1.0);
  if(!hand.gripperClosed && trigger >= analogGripperClosedThreshold_)
  {
    hand.gripperClosed = true;
    hand.graspConfirmed = false;
    publishGraspEvent(side, "gripper_closed", trigger);
    mc_rtc::log::info("[{}] {} analog gripper entered closed region at trigger={:.3f}", name(), side, trigger);
  }
  else if(hand.gripperClosed && trigger <= analogGripperOpenedThreshold_)
  {
    hand.gripperClosed = false;
    hand.graspConfirmed = false;
    publishGraspEvent(side, "gripper_opened", trigger);
    mc_rtc::log::info("[{}] {} analog gripper entered open region at trigger={:.3f}", name(), side, trigger);
  }
}

bool ViveHandBridge::confirmGrasp(HandState & hand,
                                  const std::string & side,
                                  const std::string & source,
                                  bool trustedOverride)
{
  const double trigger = hand.hasData ? std::clamp(static_cast<double>(hand.latest.trigger), 0.0, 1.0) : 0.0;
  if(trustedOverride && hand.graspConfirmed)
  {
    lastGraspNotificationStatus_ = side + " grasp was already confirmed; RViz duplicate suppressed";
    mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
    return true;
  }
  if(!hand.gripperClosed)
  {
    const bool partiallyClosed =
        gripperControlMode_ == "analog_trigger" && hand.hasData && trigger > analogGripperOpenedThreshold_;
    if(!trustedOverride && !partiallyClosed)
    {
      lastGraspNotificationStatus_ =
          side + " Grip confirmation ignored: gripper is in the open region";
      mc_rtc::log::warning("[{}] {}", name(), lastGraspNotificationStatus_);
      return false;
    }

    // A trusted RViz correction, or a Grip confirmation during partial analog closure,
    // first creates the same candidate snapshot that the old discrete close event did.
    hand.gripperClosed = true;
    publishGraspEvent(side, "gripper_closed", trigger);
  }

  publishGraspEvent(side, "grasp_notify", trigger);
  hand.graspConfirmed = true;
  if(side == "left")
  {
    ++leftGraspNotificationCount_;
  }
  else
  {
    ++rightGraspNotificationCount_;
  }
  lastGraspNotificationStatus_ = side + " grasp confirmed via " + source;
  mc_rtc::log::success("[{}] {}", name(), lastGraspNotificationStatus_);
  return true;
}

bool ViveHandBridge::resetPressed(HandState & hand) const
{
  // 当前实验固定使用 menu 作为启动/复位键，避免位掩码或触摸板产生别名事件。
  // menu 是安全/会话操作而不是任务动作：使用最新收到的按键状态，
  // 既不随实验输入延迟一起延后，也不因手柄暂时丢失追踪 (pose_is_valid=false) 而失效。
  return rawButtonsFresh(hand) && hand.rawResetButton;
}

bool ViveHandBridge::gripperPressed(HandState & hand) const
{
  if(!hand.hasData)
  {
    return false;
  }
  // grip 的用途由配置决定：旧 toggle 模式切换夹具，当前实体配置用于抓取通知。
  return hand.latest.grip_button;
}

bool ViveHandBridge::graspNotificationPressed(const HandState & hand) const
{
  if(!hand.hasData)
  {
    return false;
  }
  if(graspNotificationInput_ == "grip")
  {
    return hand.latest.grip_button;
  }
  return hand.latest.trigger >= graspNotificationTriggerThreshold_;
}

double ViveHandBridge::analogGripperOpening(HandState & hand)
{
  const double raw = std::clamp(static_cast<double>(hand.latest.trigger), 0.0, 1.0);
  double normalized = 0.0;
  if(raw >= 1.0 - analogTriggerDeadzone_)
  {
    normalized = 1.0;
  }
  else if(raw > analogTriggerDeadzone_)
  {
    normalized = (raw - analogTriggerDeadzone_) / (1.0 - 2.0 * analogTriggerDeadzone_);
  }
  const double requestedOpening = openValue_ + normalized * (closedValue_ - openValue_);
  if(!hand.analogOpeningInitialized)
  {
    hand.analogOpening = requestedOpening;
    hand.analogOpeningInitialized = true;
  }
  else
  {
    hand.analogOpening += analogTriggerFilterAlpha_ * (requestedOpening - hand.analogOpening);
  }
  hand.gripperClosed = normalized >= 0.5;
  return hand.analogOpening;
}

double ViveHandBridge::analogTriggerProgress(HandState & hand)
{
  // Same deadzone and low-pass filter as analogGripperOpening, but expressed as
  // progress along the closure path: 0 = released (pose A), 1 = fully pulled (pose D).
  const double raw = std::clamp(static_cast<double>(hand.latest.trigger), 0.0, 1.0);
  double normalized = 0.0;
  if(raw >= 1.0 - analogTriggerDeadzone_) { normalized = 1.0; }
  else if(raw > analogTriggerDeadzone_)
  {
    normalized = (raw - analogTriggerDeadzone_) / (1.0 - 2.0 * analogTriggerDeadzone_);
  }
  if(!hand.ringProgressInitialized)
  {
    hand.ringProgress = normalized;
    hand.ringProgressInitialized = true;
  }
  else
  {
    hand.ringProgress += analogTriggerFilterAlpha_ * (normalized - hand.ringProgress);
  }
  hand.gripperClosed = normalized >= 0.5;
  return hand.ringProgress;
}

bool ViveHandBridge::initializeRingPath(mc_control::fsm::Controller & ctl)
{
  if(!ringConfigValid_) { return false; }
  if(!controlGrippers_ || gripperProfile_ != "leap")
  {
    ringStatus_ = "unavailable: only the LEAP variants support the ring path";
    return false;
  }
  if(!right_.gripperReady || !ctl.robot().hasGripper(rightGripper_))
  {
    ringStatus_ = "unavailable: right LEAP gripper is not ready";
    mc_rtc::log::error("[{}] {}", name(), ringStatus_);
    return false;
  }
  const std::vector<std::string> expected = {"R_MCP_1",     "R_PIP_1",     "R_DIP_1",     "R_FINGERTIP_1",
                                             "R_MCP_2",     "R_PIP_2",     "R_DIP_2",     "R_FINGERTIP_2",
                                             "R_MCP_3",     "R_PIP_3",     "R_DIP_3",     "R_FINGERTIP_3",
                                             "R_THUMB_CMC", "R_THUMB_PIP", "R_THUMB_DIP", "R_THUMB_FINGERTIP"};
  const auto & gripper = ctl.robot().gripper(rightGripper_);
  if(gripper.activeJoints() != expected)
  {
    ringStatus_ = "unavailable: right LEAP joint order does not match the 16-joint ring keyframes";
    mc_rtc::log::error("[{}] {}", name(), ringStatus_);
    return false;
  }
  ringJointMinimum_.clear();
  ringJointMaximum_.clear();
  for(const auto & joint : expected)
  {
    const auto index = ctl.robot().jointIndexByName(joint);
    if(ctl.robot().ql().at(index).empty() || ctl.robot().qu().at(index).empty())
    {
      ringStatus_ = "unavailable: robot model has no scalar limit for " + joint;
      mc_rtc::log::error("[{}] {}", name(), ringStatus_);
      return false;
    }
    ringJointMinimum_.push_back(ctl.robot().ql().at(index).front());
    ringJointMaximum_.push_back(ctl.robot().qu().at(index).front());
  }
  // Report keyframe values that the limits will clip, so a wrong direction table is visible early.
  for(size_t k = 0; k < ringKeyframesModel_.size(); ++k)
  {
    const auto command = ringModelToCommand(ringKeyframesModel_[k]);
    for(size_t i = 0; i < expected.size(); ++i)
    {
      const double unclipped = ringJointSign_[i] * ringKeyframesModel_[k][ringJointMap_[i]] + ringJointOffset_[i];
      if(std::abs(unclipped - command[i]) > 1e-6)
      {
        mc_rtc::log::warning("[{}] ring keyframe {} clips {} from {:.1f} to {:.1f} deg", name(), "ABCD"[k],
                             expected[i], mc_rtc::constants::toDeg(unclipped),
                             mc_rtc::constants::toDeg(command[i]));
      }
    }
  }
  ringStatus_ = ringDirectionVerified_ ? "ready" : "preview only: direction table not verified";
  return true;
}

bool ViveHandBridge::ringPathActive() const
{
  return ringAvailable_ && ringDirectionVerified_ && leapTriggerPath_ == "ring";
}

std::vector<double> ViveHandBridge::ringModelTarget(double progress) const
{
  const double s = std::clamp(progress, 0.0, 1.0);
  size_t segment = 0;
  while(segment + 1 < 3 && s > ringBreakpoints_[segment + 1]) { ++segment; }
  const double span = ringBreakpoints_[segment + 1] - ringBreakpoints_[segment];
  const double u = std::clamp((s - ringBreakpoints_[segment]) / span, 0.0, 1.0);
  const auto & from = ringKeyframesModel_[segment];
  const auto & to = ringKeyframesModel_[segment + 1];
  std::vector<double> q(from.size());
  for(size_t i = 0; i < q.size(); ++i) { q[i] = (1.0 - u) * from[i] + u * to[i]; }
  return q;
}

std::vector<double> ViveHandBridge::ringModelToCommand(const std::vector<double> & modelQ) const
{
  std::vector<double> q(modelQ.size());
  for(size_t i = 0; i < q.size(); ++i)
  {
    q[i] = std::clamp(ringJointSign_[i] * modelQ[ringJointMap_[i]] + ringJointOffset_[i], ringJointMinimum_[i],
                      ringJointMaximum_[i]);
  }
  return q;
}

std::string ViveHandBridge::ringSegmentLabel(double progress) const
{
  const double s = std::clamp(progress, 0.0, 1.0);
  if(s <= 0.0) { return "A (released)"; }
  if(s <= ringBreakpoints_[1]) { return "A -> B (index wraps)"; }
  if(s <= ringBreakpoints_[2]) { return "B -> C (thumb closes ring)"; }
  if(s < 1.0) { return "C -> D (support + lock)"; }
  return "D (fully pulled)";
}

void ViveHandBridge::updateRingGripper(mc_control::fsm::Controller & ctl,
                                       HandState & hand,
                                       mc_control::Gripper & gripper)
{
  const auto target = ringModelToCommand(ringModelTarget(analogTriggerProgress(hand)));
  if(hand.ringCommandQ.size() != target.size())
  {
    // Start from the measured pose so that enabling the ring path never jumps.
    hand.ringCommandQ = gripper.curPosition();
    if(hand.ringCommandQ.size() != target.size())
    {
      mc_rtc::log::error("[{}] ring path disabled: right gripper reports {} joints", name(),
                         hand.ringCommandQ.size());
      ringAvailable_ = false;
      ringStatus_ = "disabled at runtime: wrong right gripper joint count";
      hand.ringCommandQ.clear();
      return;
    }
  }
  const double maxStep = ringMaxSpeed_ * ctl.timeStep;
  for(size_t i = 0; i < target.size(); ++i)
  {
    hand.ringCommandQ[i] += std::clamp(target[i] - hand.ringCommandQ[i], -maxStep, maxStep);
    hand.ringCommandQ[i] = std::clamp(hand.ringCommandQ[i], ringJointMinimum_[i], ringJointMaximum_[i]);
  }
  gripper.setTargetQ(hand.ringCommandQ);
}

void ViveHandBridge::addRingPathGui(mc_control::fsm::Controller & ctl)
{
  auto deg = [](const std::vector<double> & q)
  {
    std::ostringstream out;
    out << std::fixed << std::setprecision(0) << "[";
    for(size_t i = 0; i < q.size(); ++i) { out << (i ? ", " : "") << mc_rtc::constants::toDeg(q[i]); }
    out << "]";
    return out.str();
  };
  ctl.gui()->addElement(
      this, {"Avatar", "LEAP Grasp Tuning", "Right Hand", "Ring Trigger Path"},
      mc_rtc::gui::Label("Meaning",
                         []()
                         {
                           return std::string("Released trigger = A (open C, thumb out). Pulling moves A->B "
                                              "(index wraps) ->C (thumb closes ring) ->D (others support).");
                         }),
      mc_rtc::gui::Label("Ring status", [this]() -> const std::string & { return ringStatus_; }),
      mc_rtc::gui::Label("Right trigger path", [this]() { return std::string(ringPathActive() ? "ring" : "linear"); }),
      mc_rtc::gui::Label("Direction table verified", [this]() { return ringDirectionVerified_; }),
      mc_rtc::gui::Label("Joint map (slot <- model joint)", [this]() {
        std::string out;
        for(size_t i = 0; i < ringJointMap_.size(); ++i) { out += (i ? " " : "") + std::to_string(ringJointMap_[i]); }
        return out;
      }),
      mc_rtc::gui::Checkbox(
          "Use ring path for the right trigger", [this]() { return leapTriggerPath_ == "ring"; },
          [this]()
          {
            if(trackingStarted_)
            {
              ringStatus_ = "switch rejected while tracking RUNNING; pause first";
              return;
            }
            if(leapTriggerPath_ != "ring" && !ringDirectionVerified_)
            {
              ringStatus_ = "switch rejected: set leap_ring.direction_verified after the direction test";
              return;
            }
            leapTriggerPath_ = leapTriggerPath_ == "ring" ? "linear" : "ring";
            right_.ringCommandQ.clear();
            right_.ringProgressInitialized = false;
            ringStatus_ = "ready (right trigger path set to " + leapTriggerPath_ + ")";
            recordHardwareTestEvent("right trigger path set to " + leapTriggerPath_);
          }),
      mc_rtc::gui::Label("Trigger progress [0-1]", [this]() { return right_.ringProgress; }),
      mc_rtc::gui::Label("Current segment", [this]() { return ringSegmentLabel(right_.ringProgress); }),
      mc_rtc::gui::Label("Breakpoints", [this]()
                         {
                           std::ostringstream out;
                           out << ringBreakpoints_[0] << " / " << ringBreakpoints_[1] << " / " << ringBreakpoints_[2]
                               << " / " << ringBreakpoints_[3];
                           return out.str();
                         }),
      mc_rtc::gui::Label("Max joint speed [deg/s]", [this]() { return mc_rtc::constants::toDeg(ringMaxSpeed_); }),
      mc_rtc::gui::Label("A command [deg]", [this, deg]() { return deg(ringModelToCommand(ringKeyframesModel_[0])); }),
      mc_rtc::gui::Label("D command [deg]", [this, deg]() { return deg(ringModelToCommand(ringKeyframesModel_[3])); }),
      mc_rtc::gui::Button("LOAD RING A/B/C/D INTO CANDIDATES (OVERWRITES SLOTS)",
                          [this]() { leapRingCandidatesLoadRequested_ = true; }));
  ctl.logger().addLogEntry(name() + "_ring_progress", this, [this]() { return right_.ringProgress; });
  ctl.logger().addLogEntry(name() + "_ring_active", this, [this]() { return ringPathActive(); });
}

bool ViveHandBridge::leftEnabled() const
{
  return activeSide_ != "right";
}

bool ViveHandBridge::rightEnabled() const
{
  return activeSide_ != "left";
}

EXPORT_SINGLE_STATE("ViveHandBridge", ViveHandBridge)
