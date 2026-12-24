#include "SharedAutonomy.h"
//#include "../ROSSubscriber.h"

#include <mc_control/fsm/Controller.h>
#include <mc_rtc/io_utils.h>
#include <mc_tasks/ForceConstrainedTransformTask.h>
#include <algorithm>
#include <cmath>

void SharedAutonomy::configure(const mc_rtc::Configuration & config)
{
  config("enabled", enabled_);
  config("use_experiment_assistance_gate", useExperimentAssistanceGate_);
  config("experiment_assistance_key", experimentAssistanceKey_);
  config("experiment_reset_key", experimentResetKey_);
  config("single_target_blending", singleTargetBlending_);
  config("assist_offset_max_speed", assistOffsetMaxSpeed_);
  config("apply_assistance", applyAssistance_);
  config("shadow_when_assistance_off", shadowWhenAssistanceOff_);
  if(config.has("goal_offsets"))
  {
    // goal_offsets:
    //   grab_bottle: {right: [x, y, z], left: [x, y, z]}   # per hand
    //   grab_pitcher: [x, y, z]                             # same for both hands
    const auto table = config("goal_offsets");
    goalOffsets_.clear();
    for(const auto & goal : table.keys())
    {
      const auto entry = table(goal);
      GoalOffset offset;
      if(entry.isObject())
      {
        offset.right = entry("right", Eigen::Vector3d::Zero().eval());
        offset.left = entry("left", Eigen::Vector3d::Zero().eval());
      }
      else
      {
        offset.right = entry;
        offset.left = offset.right;
      }
      goalOffsets_[goal] = offset;
    }
  }
  assistOffsetMaxSpeed_ = std::max(0.0, assistOffsetMaxSpeed_);
  if(config.has("orientation_assist"))
  {
    const auto o = config("orientation_assist");
    o("enabled", orientationAssist_);
    o("hand_axis", orientationHandAxis_);
    o("max_angular_speed", orientationMaxSpeed_);
    o("max_angle", orientationMaxAngle_);
    o("freeze_distance", orientationFreezeDistance_);
  }
  if(orientationHandAxis_.norm() < 1e-9) { orientationHandAxis_ = Eigen::Vector3d(0.0, 0.0, -1.0); }
  orientationHandAxis_.normalize();
  orientationMaxSpeed_ = std::max(0.0, orientationMaxSpeed_);
  orientationMaxAngle_ = std::clamp(orientationMaxAngle_, 0.0, M_PI);
  config("overwritten_Task", overwritten_Task);
  config("translationStiffness", stiffness_);
  config("orientationStiffness", stiffnessOrientationTask_);
  config_.load(config);
}

bool SharedAutonomy::sharedAutonomyDataReady(mc_control::fsm::Controller & ctl)
{
  if(!enabled_)
  {
    return false;
  }
  if(!ctl.datastore().has("goalPredictionAlpha") || !ctl.datastore().has("currentPredictedGoal")
     || !ctl.datastore().has("mapOfGoalPositions") || !ctl.datastore().has("mapOfGoalOrientations")
     || !ctl.datastore().has("handToChoose") || !ctl.datastore().has("handsPositions")
     || !ctl.datastore().has("currentGoalName") || !ctl.datastore().has(overwritten_Task))
  {
    return false;
  }

  const auto goal = ctl.datastore().get<int>("currentPredictedGoal");
  const auto & hands = ctl.datastore().get<std::vector<char>>("handToChoose");
  const auto & positions =
      ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalPositions");
  const auto & orientations =
      ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalOrientations");
  return goal >= 0 && static_cast<size_t>(goal) < hands.size() && positions.count(goal) && orientations.count(goal);
}

void SharedAutonomy::setAssistanceStatus(const std::string & status, bool problem)
{
  if(status == assistanceStatus_) { return; }
  assistanceStatus_ = status;
  if(problem) { mc_rtc::log::warning("[{}] assistance: {}", name(), status); }
  else { mc_rtc::log::info("[{}] assistance: {}", name(), status); }
}

void SharedAutonomy::readHumanTarget(mc_control::fsm::Controller & ctl)
{
  if(!ctl.datastore().has(overwritten_Task)) { return; }
  const auto & task = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task);
  const sva::PTransformd current = task->target();
  const bool unchangedSinceOurWrite =
      lastWrittenValid_ && (current.translation() - lastWrittenTarget_.translation()).norm() < 1e-9
      && (current.rotation() - lastWrittenTarget_.rotation()).norm() < 1e-9;
  humanTarget_ = unchangedSinceOurWrite ? lastHumanTarget_ : current;
  lastHumanTarget_ = humanTarget_;
  humanTargetPosition_ = humanTarget_.translation();
  humanVirtualHand_ = virtualHandPoint(humanTarget_);
}

Eigen::Vector3d SharedAutonomy::virtualHandPoint(const sva::PTransformd & X) const
{
  // sva stores the transpose of the world orientation.
  return X.translation() + X.rotation().transpose() * virtualHandOffset_;
}

namespace
{
// Move a rotation towards another one by at most maxStep [rad].
Eigen::Quaterniond stepRotation(const Eigen::Quaterniond & from, const Eigen::Quaterniond & to, double maxStep)
{
  const double angle = from.angularDistance(to);
  if(!std::isfinite(angle)) { return Eigen::Quaterniond::Identity(); }
  if(angle <= maxStep || angle < 1e-12) { return to; }
  return from.slerp(maxStep / angle, to).normalized();
}

double rotationAngle(const Eigen::Quaterniond & q)
{
  return Eigen::Quaterniond::Identity().angularDistance(q);
}
} // namespace

Eigen::Quaterniond SharedAutonomy::desiredAssistRotation(const Eigen::Vector3d & goal, double a)
{
  orientationFrozen_ = false;
  if(!orientationAssist_ || a <= 0.0)
  {
    fullRotationValid_ = false;
    return Eigen::Quaterniond::Identity();
  }
  if(fullRotationGoal_ != currentGoalNameLog_)
  {
    fullRotationValid_ = false;
    fullRotationGoal_ = currentGoalNameLog_;
  }
  const Eigen::Vector3d toGoal = goal - humanVirtualHand_;
  if(toGoal.norm() > orientationFreezeDistance_)
  {
    const Eigen::Vector3d axis = humanTarget_.rotation().transpose() * orientationHandAxis_;
    Eigen::Quaterniond full = Eigen::Quaterniond::FromTwoVectors(axis, toGoal.normalized());
    const double angle = rotationAngle(full);
    if(!std::isfinite(angle)) { full = Eigen::Quaterniond::Identity(); }
    else if(angle > orientationMaxAngle_)
    {
      full = Eigen::Quaterniond::Identity().slerp(orientationMaxAngle_ / angle, full);
    }
    fullRotation_ = full.normalized();
    fullRotationValid_ = true;
  }
  else
  {
    orientationFrozen_ = true;
  }
  if(!fullRotationValid_) { return Eigen::Quaterniond::Identity(); }
  return Eigen::Quaterniond::Identity().slerp(std::clamp(a, 0.0, 1.0), fullRotation_).normalized();
}

void SharedAutonomy::applyAssistOffset(mc_control::fsm::Controller & ctl,
                                       const Eigen::Vector3d & desiredOffset,
                                       const Eigen::Quaterniond & desiredRotation)
{
  if(!singleTargetBlending_ || !ctl.datastore().has(overwritten_Task))
  {
    assistOffset_.setZero();
    assistRotation_.setIdentity();
    assistAngle_ = 0.0;
    lastWrittenValid_ = false;
    return;
  }
  // The offset moves towards the requested one at no more than assist_offset_max_speed,
  // both when assistance engages and when it is released.
  Eigen::Vector3d delta = desiredOffset - assistOffset_;
  if(!delta.allFinite()) { delta = -assistOffset_; }
  const double maxStep = assistOffsetMaxSpeed_ * ctl.timeStep;
  if(delta.norm() > maxStep) { delta *= maxStep / delta.norm(); }
  assistOffset_ += delta;
  assistRotation_ = stepRotation(assistRotation_, desiredRotation, orientationMaxSpeed_ * ctl.timeStep);
  assistAngle_ = rotationAngle(assistRotation_);
  if(desiredOffset.norm() < 1e-9 && assistOffset_.norm() < 1e-6 && rotationAngle(desiredRotation) < 1e-9
     && assistAngle_ < 1e-6)
  {
    // Nothing to apply: leave the operator's target in the task untouched.
    assistOffset_.setZero();
    assistRotation_.setIdentity();
    assistAngle_ = 0.0;
    blendedTargetPosition_ = humanTargetPosition_;
    blendedVirtualHand_ = humanVirtualHand_;
    lastWrittenValid_ = false;
    return;
  }
  auto & task = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task);
  // The virtual hand moves by the offset; the rotation turns the hand about the virtual
  // hand, so the plate is placed at p_cmd - R_cmd * virtualHandOffset_.
  const Eigen::Matrix3d humanRotation = humanTarget_.rotation().transpose();
  const Eigen::Matrix3d blendedRotation = assistRotation_.toRotationMatrix() * humanRotation;
  blendedVirtualHand_ = humanVirtualHand_ + assistOffset_;
  const sva::PTransformd blended(Eigen::Matrix3d(blendedRotation.transpose()),
                                 Eigen::Vector3d(blendedVirtualHand_ - blendedRotation * virtualHandOffset_));
  blendedTargetPosition_ = blended.translation();
  task->target(blended);
  lastWrittenTarget_ = blended;
  lastWrittenValid_ = true;
}

void SharedAutonomy::commandAssist(mc_control::fsm::Controller & ctl,
                                   const Eigen::Vector3d & desiredOffset,
                                   const Eigen::Quaterniond & desiredRotation)
{
  if(shadow_)
  {
    // Same rate-limited dynamics as the applied offset, but never written to the robot.
    Eigen::Vector3d delta = desiredOffset - computedOffset_;
    if(!delta.allFinite()) { delta = -computedOffset_; }
    const double maxStep = assistOffsetMaxSpeed_ * ctl.timeStep;
    if(delta.norm() > maxStep) { delta *= maxStep / delta.norm(); }
    computedOffset_ += delta;
    computedRotation_ = stepRotation(computedRotation_, desiredRotation, orientationMaxSpeed_ * ctl.timeStep);
    computedAngle_ = rotationAngle(computedRotation_);
    applyAssistOffset(ctl, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity());
  }
  else
  {
    applyAssistOffset(ctl, desiredOffset, desiredRotation);
    computedOffset_ = assistOffset_;
    computedRotation_ = assistRotation_;
    computedAngle_ = assistAngle_;
  }
}

void SharedAutonomy::fallbackToManualRetargetting(mc_control::fsm::Controller & ctl)
{
  if(ctl.datastore().has(overwritten_Task))
  {
    auto & currentHandTask = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task);
    currentHandTask->weight(800);
  }
  if(hand_taskTranslation)
  {
    hand_taskTranslation->weight(0);
    hand_taskTranslation->reset();
  }
  if(hand_taskOrientationDown)
  {
    hand_taskOrientationDown->weight(0);
    hand_taskOrientationDown->reset();
  }
}

void SharedAutonomy::addExperimentLogs(mc_control::fsm::Controller & ctl)
{
  const std::string prefix = name() + "_experiment_";
  ctl.logger().addLogEntry(prefix + "configured-enabled", this, [this]() { return enabled_; });
  ctl.logger().addLogEntry(prefix + "experiment-gate-open", this, [this]() { return experimentGateOpen_; });
  ctl.logger().addLogEntry(prefix + "single-target-blending", this, [this]() { return singleTargetBlending_; });
  ctl.logger().addLogEntry(prefix + "human-target-position", this,
                           [this]() -> const Eigen::Vector3d & { return humanTargetPosition_; });
  ctl.logger().addLogEntry(prefix + "blended-target-position", this,
                           [this]() -> const Eigen::Vector3d & { return blendedTargetPosition_; });
  ctl.logger().addLogEntry(prefix + "assist-offset", this, [this]() -> const Eigen::Vector3d & { return assistOffset_; });
  ctl.logger().addLogEntry(prefix + "computed-offset", this,
                           [this]() -> const Eigen::Vector3d & { return computedOffset_; });
  ctl.logger().addLogEntry(prefix + "human-virtual-hand", this,
                           [this]() -> const Eigen::Vector3d & { return humanVirtualHand_; });
  ctl.logger().addLogEntry(prefix + "blended-virtual-hand", this,
                           [this]() -> const Eigen::Vector3d & { return blendedVirtualHand_; });
  ctl.logger().addLogEntry(prefix + "virtual-hand-offset", this,
                           [this]() -> const Eigen::Vector3d & { return virtualHandOffset_; });
  ctl.logger().addLogEntry(prefix + "orientation-assist-enabled", this, [this]() { return orientationAssist_; });
  ctl.logger().addLogEntry(prefix + "assist-rotation-angle", this, [this]() { return assistAngle_; });
  ctl.logger().addLogEntry(prefix + "computed-rotation-angle", this, [this]() { return computedAngle_; });
  ctl.logger().addLogEntry(prefix + "assist-rotation", this, [this]() -> const Eigen::Quaterniond & {
    return assistRotation_;
  });
  ctl.logger().addLogEntry(prefix + "computed-rotation", this, [this]() -> const Eigen::Quaterniond & {
    return computedRotation_;
  });
  ctl.logger().addLogEntry(prefix + "orientation-frozen", this, [this]() { return orientationFrozen_; });
  ctl.logger().addLogEntry(prefix + "shadow", this, [this]() { return shadow_; });
  ctl.logger().addLogEntry(prefix + "apply-assistance", this, [this]() { return applyAssistance_; });
  ctl.logger().addLogEntry(prefix + "data-ready", this, [this]() { return dataReady_; });
  ctl.logger().addLogEntry(prefix + "selected-for-assistance", this, [this]() { return selectedForAssistance_; });
  ctl.logger().addLogEntry(prefix + "assistance-requested", this, [this]() { return assistanceRequested_; });
  ctl.logger().addLogEntry(prefix + "assistance-active", this, [this]() { return assistanceActive_; });
  ctl.logger().addLogEntry(
      prefix + "translation-active", this, [this]() { return translationAssistanceActive_; });
  ctl.logger().addLogEntry(
      prefix + "orientation-active", this, [this]() { return orientationAssistanceActive_; });
  ctl.logger().addLogEntry(prefix + "belief-alpha", this, [this]() { return alpha; });
  ctl.logger().addLogEntry(prefix + "effective-alpha", this, [this]() { return effectiveAlpha_; });
  ctl.logger().addLogEntry(prefix + "target-distance-m", this, [this]() { return targetDistance_; });
  ctl.logger().addLogEntry(prefix + "target-position-x", this, [this]() { return targetPosition.x(); });
  ctl.logger().addLogEntry(prefix + "target-position-y", this, [this]() { return targetPosition.y(); });
  ctl.logger().addLogEntry(prefix + "target-position-z", this, [this]() { return targetPosition.z(); });
  ctl.logger().addLogEntry(
      prefix + "active-duration-s", this, [this]() { return cumulativeActiveDuration_; });
  ctl.logger().addLogEntry(
      prefix + "current-episode-duration-s", this, [this]() { return currentEpisodeDuration_; });
  ctl.logger().addLogEntry(prefix + "active-episode-count", this, [this]() { return activeEpisodeCount_; });
  ctl.logger().addLogEntry(
      prefix + "current-goal", this, [this]() -> const std::string & { return currentGoalNameLog_; });
}

void SharedAutonomy::updateAssistanceMetrics(mc_control::fsm::Controller & ctl,
                                             bool active,
                                             bool translationActive,
                                             bool orientationActive,
                                             double effectiveAlpha)
{
  assistanceActive_ = active;
  translationAssistanceActive_ = translationActive;
  orientationAssistanceActive_ = orientationActive;
  effectiveAlpha_ = active ? effectiveAlpha : 0.0;

  if(active)
  {
    cumulativeActiveDuration_ += ctl.timeStep;
    currentEpisodeDuration_ += ctl.timeStep;
  }

  if(active && !previousAssistanceActive_)
  {
    activeEpisodeCount_++;
    currentEpisodeDuration_ = ctl.timeStep;
    mc_rtc::log::success("[{}] 共享自主开始生效：goal={}, alpha={:.3f}", name(), currentGoalNameLog_,
                         effectiveAlpha_);
  }
  else if(!active && previousAssistanceActive_)
  {
    mc_rtc::log::info("[{}] 共享自主停止：goal={}, 本段={:.3f}s，累计={:.3f}s", name(),
                      currentGoalNameLog_, currentEpisodeDuration_, cumulativeActiveDuration_);
    currentEpisodeDuration_ = 0.0;
  }

  previousAssistanceActive_ = active;
}

void SharedAutonomy::start(mc_control::fsm::Controller & ctl)
{
  if(!config_.has("robot") || (config_.has("robot") && !config_("robot").has(ctl.robot().name())))
  {
    mc_rtc::log::error_and_throw<std::runtime_error>("[{}] No robot {} defined in the YAML configuration", name(),
                                                     ctl.robot().name());
  }
  auto rConfig = config_("robot")(ctl.robot().name());
  rConfig("target_frame", target_frame_);
  rConfig("activeJoints", activeJoints_);
  rConfig("body_frame_relative_pose", X_body_frame);
  rConfig("virtual_hand_offset", virtualHandOffset_);
  arm_Task = overwritten_Task + "::active";
  overwritten_Task += "Task";
  ctl.datastore().make<bool>("enableTranslationTask" + name(), true);
  ctl.datastore().make<bool>("enableOrientationTask" + name(), true);

  alpha = 0.00;
  currentGoal = 0;
  //targetPositions = ctl.datastore().get<std::vector<double>>("targetPositions");
  //targetOrientations = ctl.datastore().get<std::vector<double>>("targetOrientations");
  if(ctl.datastore().has("mapOfGoalPositions"))
  {
    mapOfGoalPositions = ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalPositions");
  }
  if(ctl.datastore().has("mapOfGoalOrientations"))
  {
    mapOfGoalOrientations = ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalOrientations");
  }

  if (sharedAutonomyDataReady(ctl))
  {
    alpha = ctl.datastore().get<double>("goalPredictionAlpha");
    currentGoal = ctl.datastore().get<int>("currentPredictedGoal");
    handToChoose = ctl.datastore().get<std::vector<char>>("handToChoose")[currentGoal];
    if(mapOfGoalPositions[currentGoal].size() == 0)
    {
      auto & currentHandTaskTranslation = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task)->target().translation();
      targetPosition = {currentHandTaskTranslation[0], currentHandTaskTranslation[1], currentHandTaskTranslation[2]};
    }
    else if(mapOfGoalPositions[currentGoal].size() == 3)
    {
      targetPosition = {mapOfGoalPositions[currentGoal][0], mapOfGoalPositions[currentGoal][1], mapOfGoalPositions[currentGoal][2]};
      targetOrientation = {mapOfGoalOrientations[currentGoal][0], mapOfGoalOrientations[currentGoal][1], mapOfGoalOrientations[currentGoal][2], mapOfGoalOrientations[currentGoal][3]};
    }
    else
    {
      unsigned int i = 0;
      int distanceIndex = 0;
      int orientationIndex = 0;
      double minDistance = 1000.0;
      auto & handsPositions = ctl.datastore().get<std::vector<double>>("handsPositions");
      if(handToChoose == "r")
      {
        while(i < mapOfGoalPositions[currentGoal].size()/3)
        {
          double distance3D = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][i*3] - handsPositions[0], 2) + std::pow(mapOfGoalPositions[currentGoal][i*3+1] - handsPositions[1], 2)
                            + std::pow(mapOfGoalPositions[currentGoal][i*3+2] - handsPositions[2], 2));
          if(distance3D <= minDistance)
          {
            minDistance = distance3D;
            distanceIndex = i*3;
            orientationIndex = i*4;
          }
          i++;
        }
      }
      else
      {
        while(i < mapOfGoalPositions[currentGoal].size()/3)
        {
          double distance3D = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][i*3] - handsPositions[3], 2) + std::pow(mapOfGoalPositions[currentGoal][i*3+1] - handsPositions[4], 2)
                            + std::pow(mapOfGoalPositions[currentGoal][i*3+2] - handsPositions[5], 2));
          if(distance3D <= minDistance)
          {
            minDistance = distance3D;
            distanceIndex = i*3;
            orientationIndex = i*4;
          }
          i++;
        }
      }
      targetPosition = {mapOfGoalPositions[currentGoal][distanceIndex], mapOfGoalPositions[currentGoal][distanceIndex+1], mapOfGoalPositions[currentGoal][distanceIndex+2]};
      targetOrientation = {mapOfGoalOrientations[currentGoal][orientationIndex], mapOfGoalOrientations[currentGoal][orientationIndex+1], mapOfGoalOrientations[currentGoal][orientationIndex+2], mapOfGoalOrientations[currentGoal][orientationIndex+3]};
    }
  }

  Eigen::Vector3d look_at_vector = config_("look_at_vector");
  Eigen::Vector3d look_down_vector = config_("look_down_vector");
  targetOrientationDown = config_("look_down_target_vector");
  frame_ = mc_rbdyn::RobotFrame::make(name() + "ControlFrame", ctl.robot().frame(target_frame_), X_body_frame, false);
  hand_taskTranslation = std::make_shared<mc_tasks::TransformTask>(ctl.robot().frame(name() + "ControlFrame"), stiffness_, weight_);
  //hand_taskTranslation->stiffness(dimStiffness_ * stiffness_);
  //hand_taskOrientation = std::make_shared<mc_tasks::LookAtTask>(ctl.robot().frame(name() + "ControlFrame"), look_at_vector, stiffnessOrientationTask_, weightOrientationTask);
  hand_taskOrientationDown = std::make_shared<mc_tasks::VectorOrientationTask>(ctl.robot().frame(name() + "ControlFrame"), look_down_vector, stiffnessOrientationTask_, weightOrientationTask);

  if(activeJoints_.size())
  {
    mc_rtc::log::info("[{}] Active joints: [{}]", name(), mc_rtc::io::to_string(activeJoints_));
    hand_taskTranslation->selectActiveJoints(activeJoints_);
    //hand_taskOrientation->selectActiveJoints(activeJoints_);
    hand_taskOrientationDown->selectActiveJoints(activeJoints_);
  }

  hand_taskTranslation->reset();
  //hand_taskOrientation->reset();
  hand_taskOrientationDown->reset();
  dimWeight_[0] = 0.0;
  dimWeight_[1] = 0.0;
  dimWeight_[2] = 0.0;
  hand_taskTranslation->dimWeight(dimWeight_);
  ctl.datastore().make<std::shared_ptr<mc_tasks::TransformTask>>(name() + "TaskTranslation", hand_taskTranslation);
  ctl.datastore().make<std::shared_ptr<mc_tasks::LookAtTask>>(name() + "TaskOrientation", hand_taskOrientation);
  ctl.datastore().make<std::shared_ptr<mc_tasks::VectorOrientationTask>>(name() + "TaskOrientationDown", hand_taskOrientationDown);
  if(!singleTargetBlending_)
  {
    ctl.solver().addTask(hand_taskTranslation);
  }
  assistOffset_.setZero();
  computedOffset_.setZero();
  assistRotation_.setIdentity();
  computedRotation_.setIdentity();
  assistAngle_ = 0.0;
  computedAngle_ = 0.0;
  fullRotationValid_ = false;
  orientationFrozen_ = false;
  lastWrittenValid_ = false;
  // Initialise the logged operator/blended targets so the first log rows are meaningful.
  readHumanTarget(ctl);
  blendedTargetPosition_ = humanTargetPosition_;
  blendedVirtualHand_ = humanVirtualHand_;
  mc_rtc::log::info("[{}] Shared-autonomy execution mode: {}", name(),
                    singleTargetBlending_ ? "single blended hand target (rate-limited offset)"
                                          : "legacy dual weighted QP tasks");
  if(singleTargetBlending_)
  {
    mc_rtc::log::info("[{}] virtual hand offset (hand frame) = [{:.3f}, {:.3f}, {:.3f}] m, orientation assist = {}",
                      name(), virtualHandOffset_.x(), virtualHandOffset_.y(), virtualHandOffset_.z(),
                      orientationAssist_ ? "on" : "off");
  }
  assistanceStatus_ = "starting";
  ctl.gui()->addElement(
      this, {"Avatar", "Shared Autonomy", name()},
      mc_rtc::gui::Label("Status", [this]() -> const std::string & { return assistanceStatus_; }),
      mc_rtc::gui::Label("Goal", [this]() -> const std::string & { return currentGoalNameLog_; }),
      mc_rtc::gui::Label("Alpha", [this]() { return effectiveAlpha_; }),
      mc_rtc::gui::Label("Assist offset [m]", [this]() { return assistOffset_.norm(); }),
      mc_rtc::gui::Label("Computed offset [m] (shadow or applied)", [this]() { return computedOffset_.norm(); }),
      mc_rtc::gui::Label("Assist rotation [deg]", [this]() { return assistAngle_ * 180.0 / M_PI; }),
      mc_rtc::gui::Label("Computed rotation [deg]", [this]() { return computedAngle_ * 180.0 / M_PI; }),
      mc_rtc::gui::Checkbox(
          "Apply assistance to the robot (unchecked = shadow only)", [this]() { return applyAssistance_; },
          [this]() {
            applyAssistance_ = !applyAssistance_;
            mc_rtc::log::warning("[{}] apply_assistance set to {} from the GUI", name(), applyAssistance_);
          }),
      mc_rtc::gui::Label("Mode", [this]() {
        return std::string(singleTargetBlending_ ? "single target (offset)" : "legacy dual task");
      }));
  //ctl.solver().addTask(hand_taskOrientation);
  ctl.solver().addTask(hand_taskOrientationDown);

  dataReady_ = false;
  selectedForAssistance_ = false;
  assistanceRequested_ = false;
  assistanceActive_ = false;
  translationAssistanceActive_ = false;
  orientationAssistanceActive_ = false;
  previousAssistanceActive_ = false;
  effectiveAlpha_ = 0.0;
  targetDistance_ = 0.0;
  cumulativeActiveDuration_ = 0.0;
  currentEpisodeDuration_ = 0.0;
  activeEpisodeCount_ = 0;
  currentGoalNameLog_ = "none";
  addExperimentLogs(ctl);
}

void SharedAutonomy::clearTrialState(mc_control::fsm::Controller &)
{
  // The applied offset is not snapped to zero: it keeps decaying at assist_offset_max_speed so the
  // held target never jumps. Everything that carries over between trials is cleared.
  computedOffset_.setZero();
  computedRotation_.setIdentity();
  computedAngle_ = 0.0;
  fullRotationValid_ = false;
  orientationFrozen_ = false;
  fullRotationGoal_.clear();
  selectedForAssistance_ = false;
  assistanceRequested_ = false;
  currentGoalNameLog_ = "none";
  targetDistance_ = 0.0;
  mc_rtc::log::info("[{}] experiment reset: assistance state cleared (applied offset {:.3f} m decays)", name(),
                    assistOffset_.norm());
}

bool SharedAutonomy::run(mc_control::fsm::Controller & ctl)
{
  if(ctl.datastore().has(experimentResetKey_))
  {
    const int count = ctl.datastore().get<int>(experimentResetKey_);
    if(lastExperimentResetCount_ >= 0 && count != lastExperimentResetCount_) { clearTrialState(ctl); }
    lastExperimentResetCount_ = count;
  }
  // Read the operator's hand target once, before this state writes anything this cycle.
  readHumanTarget(ctl);
  experimentGateOpen_ = !useExperimentAssistanceGate_
                        || (ctl.datastore().has(experimentAssistanceKey_)
                            && ctl.datastore().get<bool>(experimentAssistanceKey_));
  // shadow_: compute and log the assistance without applying it (single-target mode only).
  shadow_ = singleTargetBlending_
            && ((experimentGateOpen_ && !applyAssistance_) || (!experimentGateOpen_ && shadowWhenAssistanceOff_));
  const bool computeAssistance = (experimentGateOpen_ && applyAssistance_) || shadow_;
  if(!computeAssistance)
  {
    setAssistanceStatus(experimentGateOpen_ ? "OFF: apply_assistance is false (legacy dual-task mode has no shadow)"
                                            : "OFF: current condition has no assistance",
                        false);
    fallbackToManualRetargetting(ctl);
    fullRotationValid_ = false;
    orientationFrozen_ = false;
    commandAssist(ctl, Eigen::Vector3d::Zero());
    dataReady_ = false;
    selectedForAssistance_ = false;
    assistanceRequested_ = false;
    currentGoalNameLog_ = "none";
    targetDistance_ = 0.0;
    updateAssistanceMetrics(ctl, false, false, false, 0.0);
    output("OK");
    return true;
  }

  // intent/goal 层还没有启动时，共享自主保持打开但不介入，避免影响基础遥操作。
  dataReady_ = sharedAutonomyDataReady(ctl);
  if(!dataReady_)
  {
    // Logged on every transition (not only once per run): an assistance condition that
    // silently behaves like manual teleoperation would invalidate the experiment.
    if(!enabled_) { setAssistanceStatus("OFF: shared autonomy disabled in the configuration", false); }
    else if(shadow_) { setAssistanceStatus("SHADOW WAITING: no intent/goal data to evaluate", false); }
    else
    {
      setAssistanceStatus("WAITING: assistance allowed but no intent/goal data, running as manual teleoperation",
                          true);
    }
    fallbackToManualRetargetting(ctl);
    fullRotationValid_ = false;
    orientationFrozen_ = false;
    commandAssist(ctl, Eigen::Vector3d::Zero());
    selectedForAssistance_ = false;
    assistanceRequested_ = false;
    currentGoalNameLog_ = "none";
    targetDistance_ = 0.0;
    updateAssistanceMetrics(ctl, false, false, false, 0.0);
    output("OK");
    return true;
  }
  warnedMissingData_ = false;

  const std::string type_ = config_("type");
  const bool dualHandIntent = ctl.datastore().has("IntentRecognitionBridgeDualHandActive")
                              && ctl.datastore().get<bool>("IntentRecognitionBridgeDualHandActive");
  alpha = ctl.datastore().get<double>("goalPredictionAlpha");
  currentGoal = ctl.datastore().get<int>("currentPredictedGoal");
  if(dualHandIntent)
  {
    const auto & hands = ctl.datastore().get<std::vector<char>>("handToChoose");
    const auto & probabilities = ctl.datastore().get<std::vector<double>>("goalProbabilities");
    const char expectedHand = type_ == "l" ? 'l' : 'r';
    double bestBelief = -1.0;
    for(size_t i = 0; i < hands.size() && i < probabilities.size(); ++i)
    {
      if(hands[i] == expectedHand && probabilities[i] > bestBelief)
      {
        bestBelief = probabilities[i];
        currentGoal = static_cast<int>(i);
      }
    }
    const std::string alphaKey = expectedHand == 'l' ? "goalPredictionAlphaLeft" : "goalPredictionAlphaRight";
    if(ctl.datastore().has(alphaKey))
    {
      alpha = ctl.datastore().get<double>(alphaKey);
    }
  }
  mapOfGoalPositions = ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalPositions");
  mapOfGoalOrientations = ctl.datastore().get<std::unordered_map<int, std::vector<double>>>("mapOfGoalOrientations");
  //targetPosition = {targetPositions[currentGoal*3], targetPositions[currentGoal*3+1], targetPositions[currentGoal*3+2]};
  //targetOrientation = {targetOrientations[currentGoal*4], targetOrientations[currentGoal*4+1], targetOrientations[currentGoal*4+2], targetOrientations[currentGoal*4+3]};
  handToChoose = ctl.datastore().get<std::vector<char>>("handToChoose")[currentGoal];
  auto & enableTranslationTask = ctl.datastore().get<bool>("enableTranslationTask" + name());
  auto & enableOrientationTask = ctl.datastore().get<bool>("enableOrientationTask" + name());
  double minDistance = 1000.0;
  double newStiffness = stiffness_;
  if(!singleTargetBlending_)
  {
    // Legacy dual-task mode: stiffen the assistance task close to the goal.
    // eval() is [angular error; linear error]; the original code used eval()[0], a
    // signed rotation error, which made exp() explode for negative values. Use the
    // translation distance instead, which bounds the stiffness to [gamma, 151 gamma].
    const double gammaStiffness = stiffness_;
    const double alphaStiffness = gammaStiffness * 150;
    const double betaStiffness = 1000.0;
    const double distance = hand_taskTranslation->eval().tail<3>().norm();
    newStiffness = gammaStiffness + alphaStiffness * std::exp(-betaStiffness * distance);
  }
  //handToChoose = 'r';

  if(mapOfGoalPositions[currentGoal].size() == 0)
  {
    auto & currentHandTaskTranslation = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task)->target().translation();
    targetPosition = {currentHandTaskTranslation[0], currentHandTaskTranslation[1], currentHandTaskTranslation[2]};
  }
  else if(mapOfGoalPositions[currentGoal].size() == 3)
  {
    targetPosition = {mapOfGoalPositions[currentGoal][0], mapOfGoalPositions[currentGoal][1], mapOfGoalPositions[currentGoal][2]};
    //targetOrientation = {mapOfGoalOrientations[currentGoal][0], mapOfGoalOrientations[currentGoal][1], mapOfGoalOrientations[currentGoal][2], mapOfGoalOrientations[currentGoal][3]};
    auto & handsPositions = ctl.datastore().get<std::vector<double>>("handsPositions");
    if(handToChoose == "r")
    {
      minDistance = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][0] - handsPositions[0], 2) + std::pow(mapOfGoalPositions[currentGoal][1] - handsPositions[1], 2)
                          + std::pow(mapOfGoalPositions[currentGoal][2] - handsPositions[2], 2));
    }
    else
    {
      minDistance = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][0] - handsPositions[3], 2) + std::pow(mapOfGoalPositions[currentGoal][1] - handsPositions[4], 2)
                          + std::pow(mapOfGoalPositions[currentGoal][2] - handsPositions[5], 2));
    }
  }
  else
  {
    unsigned int i = 0;
    unsigned int j = 0;
    int distanceIndex = 0;
    int orientationIndex =0;
    auto & handsPositions = ctl.datastore().get<std::vector<double>>("handsPositions");
    if(handToChoose == "r")
    {
      while(i < mapOfGoalPositions[currentGoal].size())
      {
        double distance3D = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][i] - handsPositions[0], 2) + std::pow(mapOfGoalPositions[currentGoal][i+1] - handsPositions[1], 2)
                          + std::pow(mapOfGoalPositions[currentGoal][i+2] - handsPositions[2], 2));
        if(distance3D < minDistance)
        {
          minDistance = distance3D;
          distanceIndex = i;
          orientationIndex = j;
        }
        i+=3;
        j+=4;
      }
    }
    else
    {
      while(i < mapOfGoalPositions[currentGoal].size())
      {
        double distance3D = std::sqrt(std::pow(mapOfGoalPositions[currentGoal][i] - handsPositions[3], 2) + std::pow(mapOfGoalPositions[currentGoal][i+1] - handsPositions[4], 2)
                          + std::pow(mapOfGoalPositions[currentGoal][i+2] - handsPositions[5], 2));
        if(distance3D < minDistance)
        {
          minDistance = distance3D;
          distanceIndex = i;
          orientationIndex = j;
        }
        i+=3;
        j+=4;
      }
    }
    targetPosition = {mapOfGoalPositions[currentGoal][distanceIndex], mapOfGoalPositions[currentGoal][distanceIndex+1], mapOfGoalPositions[currentGoal][distanceIndex+2]};
    //targetOrientation = {mapOfGoalOrientations[currentGoal][orientationIndex], mapOfGoalOrientations[currentGoal][orientationIndex+1], mapOfGoalOrientations[currentGoal][orientationIndex+2], mapOfGoalOrientations[currentGoal][orientationIndex+3]};
  }

  if(minDistance < limitDistanceTranslation)
    enableTranslationTask = false;
  else
    enableTranslationTask = true;
  if(minDistance < limitDistanceOrientation)
    enableOrientationTask = false;
  else
    enableOrientationTask = true;
  targetDistance_ = minDistance;

  //std::cout << "Target position: " << targetPosition << std::endl;
  //std::cout << "Target orientation: " << targetOrientation.w() << ", " << targetOrientation.x() << ", " << targetOrientation.y() << ", " << targetOrientation.z() << std::endl;

  const auto & goalNames = ctl.datastore().get<std::vector<std::string>>("goalsName");
  currentGoalNameLog_ = currentGoal >= 0 && static_cast<size_t>(currentGoal) < goalNames.size()
                            ? goalNames[static_cast<size_t>(currentGoal)]
                            : ctl.datastore().get<std::string>("currentGoalName");
  selectedForAssistance_ = type_.compare(handToChoose) == 0;
  // 原版由 ROS/Unity retargetting 的 active 状态放行；Vive 桥直接写 task，旧状态不会变为 true。
  // 保留原条件，同时用 Vive 的双手启动确认作为 ROS2 直连链路的放行条件。
  const std::string viveTrackingKey = ctl.datastore().has("ANA::Vive::tracking_started")
                                          ? "ANA::Vive::tracking_started"
                                          : "ANA::ViveHandBridge::tracking_started";
  const bool legacyRetargettingActive = ctl.datastore().has(arm_Task)
                                        && ctl.datastore().call<bool>(arm_Task);
  const bool viveTrackingStarted = ctl.datastore().has(viveTrackingKey)
                                   && ctl.datastore().call<bool>(viveTrackingKey);
  const bool armActive = selectedForAssistance_ && alpha > 0.0
                         && (legacyRetargettingActive || viveTrackingStarted);
  assistanceRequested_ = selectedForAssistance_ && alpha > 0.0 && armActive;
  if(assistanceRequested_)
  {
    // RHPS1 的基础姿态令夹具伸出轴保持水平。瓶子、水壶和调料瓶均沿用该姿态，
    // 让夹口从侧面接近，其伸出方向与容器的竖直长轴垂直。
    Eigen::Vector3d newTargetOrientationDown = targetOrientationDown;
    auto & currentGoalName = currentGoalNameLog_;
    // Per-goal grasp offsets [m] in the robot world frame, from goal_offsets in the YAML.
    const auto goalOffset = goalOffsets_.find(currentGoalName);
    if(goalOffset != goalOffsets_.end())
    {
      targetPosition += type_.compare("r") == 0 ? goalOffset->second.right : goalOffset->second.left;
    }
    if(!singleTargetBlending_)
    {
      hand_taskTranslation->target(sva::PTransformd(targetPosition));
      hand_taskTranslation->stiffness(newStiffness);
    }
    //hand_taskOrientation->target(targetPosition);
    hand_taskOrientationDown->targetVector(newTargetOrientationDown);
    //hand_taskTranslation->refVelB(sva::MotionVecd(ref_vel_.angular(), Eigen::Vector3d::Zero()));

    auto & currentHandTask = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task);
    auto & needToWait = ctl.datastore().get<bool>("needToWait");
    bool needToWaitBis = needToWait;
    if(currentGoalName.find("grab") == std::string::npos)
    {
      needToWaitBis = false;
      enableTranslationTask = true;
      enableOrientationTask = true;
    }
    else
    {
      std::string objectName = currentGoalName.substr(currentGoalName.find('_')+1);
      auto & tableCollision = ctl.datastore().get<std::unordered_map<std::string, bool>>("tableCollision");
      if(!tableCollision[objectName])
        needToWaitBis = true;
    }

    const bool translationAssist = enableTranslationTask && !needToWaitBis;
    if(singleTargetBlending_)
    {
      // blended = (1 - alpha) * operator + alpha * goal  <=>  operator + alpha * (goal - operator),
      // applied to the virtual hand (the plate itself when virtual_hand_offset is zero).
      const double a = std::clamp(alpha, 0.0, 1.0);
      targetDistance_ = (targetPosition - humanVirtualHand_).norm();
      const Eigen::Quaterniond desiredRotation =
          desiredAssistRotation(targetPosition, translationAssist ? a : 0.0);
      commandAssist(ctl,
                    translationAssist ? Eigen::Vector3d(a * (targetPosition - humanVirtualHand_))
                                      : Eigen::Vector3d::Zero(),
                    desiredRotation);
      hand_taskTranslation->weight(0);
      currentHandTask->weight(800);
    }
    else if(!translationAssist)
    {
      hand_taskTranslation->weight(0);
      currentHandTask->weight(800);
    }
    else
    {
      hand_taskTranslation->weight(800*alpha);
      currentHandTask->weight(800*(1-alpha));
    }
    // Single-target mode corrects the orientation (if enabled) inside the blended target;
    // the legacy orientation task stays off.
    if(singleTargetBlending_ || !enableOrientationTask || needToWaitBis)
    {
      hand_taskOrientationDown->weight(0);
    }
    else
    {
      hand_taskOrientationDown->weight(800*alpha);
    }
    const bool translationActive = translationAssist && alpha > 0.0;
    const bool orientationActive =
        singleTargetBlending_ ? (orientationAssist_ && translationAssist && alpha > 0.0 && fullRotationValid_)
                              : (enableOrientationTask && !needToWaitBis && alpha > 0.0);
    if(shadow_)
    {
      setAssistanceStatus(translationActive ? "SHADOW: would assist towards " + currentGoalNameLog_ + " (not applied)"
                                            : "SHADOW HOLD: goal " + currentGoalNameLog_ + " predicted, would wait",
                          false);
      // Metrics count applied assistance only; the shadow offset is logged separately.
      updateAssistanceMetrics(ctl, false, false, false, 0.0);
    }
    else
    {
      setAssistanceStatus(translationActive ? "ACTIVE: assisting towards " + currentGoalNameLog_
                                            : "HOLD: goal " + currentGoalNameLog_ + " predicted but assistance waits",
                          false);
      updateAssistanceMetrics(
          ctl, translationActive || orientationActive, translationActive, orientationActive, alpha);
    }
  }
  else
  {
    auto & currentHandTask = ctl.datastore().get<std::shared_ptr<mc_tasks::ForceConstrainedTransformTask>>(overwritten_Task);
    currentHandTask->weight(800);
    hand_taskTranslation->reset();
    //hand_taskOrientation->reset();
    hand_taskOrientationDown->reset();
    fullRotationValid_ = false;
    orientationFrozen_ = false;
    commandAssist(ctl, Eigen::Vector3d::Zero());
    setAssistanceStatus(std::string(shadow_ ? "SHADOW " : "")
                            + (!selectedForAssistance_ ? "IDLE: predicted goal belongs to the other hand"
                                                       : "IDLE: alpha = 0 (low confidence or stale intent)"),
                        false);
    updateAssistanceMetrics(ctl, false, false, false, 0.0);
  }

  output("OK");
  return true;
}

void SharedAutonomy::teardown(mc_control::fsm::Controller & ctl) {
  mc_rtc::log::info("[{}] 共享自主实验汇总：累计生效={:.3f}s，生效段数={}", name(),
                    cumulativeActiveDuration_, activeEpisodeCount_);
  ctl.gui()->removeElements(this);
  ctl.logger().removeLogEntries(this);
}

EXPORT_SINGLE_STATE("SharedAutonomy", SharedAutonomy)
