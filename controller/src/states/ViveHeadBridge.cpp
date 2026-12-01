#include "ViveHeadBridge.h"

#include <mc_control/fsm/Controller.h>
#include <mc_rtc/gui.h>
#include <mc_rtc/logging.h>

#include <algorithm>
#include <cmath>

namespace
{
double wrapAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
} // namespace

void ViveHeadBridge::configure(const mc_rtc::Configuration & config)
{
  config("topic", topic_);
  config("waist_topic", waistTopic_);
  config("task", taskName_);
  config("enable", enable_);
  config("head_control_modes", headControlModes_);
  config("zero_request_key", zeroRequestKey_);
  config("require_external_zero", requireExternalZero_);
  config("head_rotation_axis_mode", headRotationAxisMode_);
  config("head_pitch_gain", headPitchGain_);
  config("resume_blend_duration", resumeBlendDuration_);
  config("use_experiment_delay", useExperimentDelay_);
  config("experiment_delay_key", experimentDelayKey_);
  config("experiment_session_key", experimentSessionKey_);
  config("experiment_condition_ready_key", experimentConditionReadyKey_);
}

void ViveHeadBridge::start(mc_control::fsm::Controller & ctl)
{
  if(!rclcpp::ok())
  {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
    ownsRclcpp_ = true;
  }

  node_ = std::make_shared<rclcpp::Node>("ana_vive_head_bridge");
  // 头显在 ViveSimpleInterface 里按 tracker 消息发布，这里只取旋转来控制机器人头部。
  hmdSub_ = node_->create_subscription<Tracker>(topic_, 10, [this](const Tracker::SharedPtr msg) { onHmd(msg); });
  if(headRotationAxisMode_ == 4)
  {
    // 模式 4：头部左右相对 waist tracker（转身时头不跟着转），上下取 HMD 视线仰角。
    waistSub_ =
        node_->create_subscription<Tracker>(waistTopic_, 10, [this](const Tracker::SharedPtr msg) { onWaist(msg); });
  }

  if(ctl.datastore().has(taskName_))
  {
    task_ = ctl.datastore().get<std::shared_ptr<mc_tasks::TransformTask>>(taskName_);
    zeroRobot_ = task_->target();
  }
  else
  {
    mc_rtc::log::warning("[{}] Missing datastore task {}", name(), taskName_);
  }

  ctl.gui()->addElement(this, {"Avatar", "Vive"},
                        mc_rtc::gui::Button("Set head zero", [this]() { setZero(); }),
                        mc_rtc::gui::Checkbox("Head bridge enabled", [this]() { return enable_; },
                                              [this]() { enable_ = !enable_; }),
                        mc_rtc::gui::Label("HMD data", [this]() { return hasData_; }),
                        mc_rtc::gui::Label("HMD zeroed", [this]() { return zeroed_; }),
                        mc_rtc::gui::Label("Head waist data (mode 4)", [this]() { return hasWaistData_; }),
                        mc_rtc::gui::Label("Head yaw/pitch cmd [deg]", [this]() {
                          return std::to_string(static_cast<int>(std::lround(headYawCmd_ * 180.0 / M_PI))) + " / "
                                 + std::to_string(static_cast<int>(std::lround(headPitchCmd_ * 180.0 / M_PI)));
                        }),
                        mc_rtc::gui::Label("HMD input delay [s]", [this]() { return inputDelay_; }),
                        mc_rtc::gui::Label("HMD experiment session", [this]() -> const std::string & {
                          return experimentSessionId_;
                        }),
                        mc_rtc::gui::Label("Require external head zero", [this]() { return requireExternalZero_; }));

  if(!ctl.datastore().has(holdKey_))
  {
    ctl.datastore().make<sva::PTransformd>(holdKey_, sva::PTransformd::Identity());
  }

  if(!ctl.datastore().has(zeroRequestKey_))
  {
    // ViveHandBridge 在双手同时按复位键时会把这个标志置为 true。
    // 头部 bridge 在 run() 中消费这个请求并立刻清回 false。
    ctl.datastore().make<bool>(zeroRequestKey_, false);
  }

  mc_rtc::log::success("[{}] Subscribed to {}", name(), topic_);
  if(waistSub_)
  {
    mc_rtc::log::success("[{}] Mode 4: head yaw relative to waist tracker {}", name(), waistTopic_);
  }
  ctl.logger().addLogEntry(name() + "_head-yaw-cmd-rad", this, [this]() { return headYawCmd_; });
  ctl.logger().addLogEntry(name() + "_head-pitch-cmd-rad", this, [this]() { return headPitchCmd_; });
  ctl.logger().addLogEntry(name() + "_waist-yaw-delta-rad", this, [this]() { return waistYawDelta_; });
  mc_rtc::log::info("[{}] Head rotation axis mode: {}", name(), headRotationAxisMode_);
  mc_rtc::log::info("[{}] Head pitch gain: {}", name(), headPitchGain_);
  ctl.logger().addLogEntry(name() + "_experiment_input-delay-s", this, [this]() { return inputDelay_; });
  ctl.logger().addLogEntry(name() + "_experiment_session-id", this, [this]() -> const std::string & {
    return experimentSessionId_;
  });
}

bool ViveHeadBridge::run(mc_control::fsm::Controller & ctl)
{
  syncExperimentInput(ctl);
  rclcpp::spin_some(node_);
  selectDelayedHmd();

  const std::string trackingKey = "ANA::Vive::tracking_started";
  const bool trackingGateAvailable = ctl.datastore().has(trackingKey);
  const bool trackingActive = !trackingGateAvailable || ctl.datastore().call<bool>(trackingKey);
  const std::string controlModeKey = "ANA::Vive::control_mode";
  const std::string controlMode =
      ctl.datastore().has(controlModeKey) ? ctl.datastore().call<std::string>(controlModeKey) : "both";
  const bool headControlAllowed =
      std::find(headControlModes_.begin(), headControlModes_.end(), controlMode) != headControlModes_.end();
  if(!trackingActive || !headControlAllowed)
  {
    // 暂停 / 非头部控制模式：保持最后一次 HMD 指令（否则 ANA::HeadRetargeting 每周期写入的
    // 启动姿态会把头拉回正前方）。实验复位期间 ViveHandBridge 同时更新 hold_target。
    holdTarget(ctl);
    output("OK");
    return true;
  }

  if(ctl.datastore().has(zeroRequestKey_))
  {
    auto & zeroRequested = ctl.datastore().get<bool>(zeroRequestKey_);
    if(zeroRequested && hasData_ && task_)
    {
      mc_rtc::log::info("[{}] Consuming external head zero request", name());
      setZero();
      zeroRequested = false;
    }
  }

  if(!enable_ || !hasData_ || !task_)
  {
    // HMD 数据暂时中断时同样保持，避免头突然转回正前方。
    holdTarget(ctl);
    output("OK");
    return true;
  }

  if(!zeroed_)
  {
    if(requireExternalZero_)
    {
      // 启动阶段等待 ViveHandBridge 的双手确认复位，避免 HMD 第一帧姿态被自动拿来当零点。
      task_->target(zeroRobot_);
      task_->refVelB(sva::MotionVecd::Zero());
      output("OK");
      return true;
    }
    else
    {
      // 第一次收到有效头显数据时自动记录零点，之后按相对旋转驱动头部。
      setZero();
    }
  }

  sva::PTransformd target = zeroRobot_;
  if(headRotationAxisMode_ == 4)
  {
    // 与模式 3 相同的组合方式与符号（纯左右 / 纯上下时完全一致）。
    target.rotation() = zeroRobot_.rotation() * waistRelativeHeadDelta();
    commandTarget(ctl, target);
    output("OK");
    return true;
  }
  const Eigen::Matrix3d currentHmd = viveRotation(latest_);
  // 模式 3 在按下复位时的 HMD 局部坐标中计算相对旋转，不再依赖房间朝向。
  Eigen::Matrix3d delta;
  if(headRotationAxisMode_ == 3)
  {
    delta = zeroHmd_.transpose() * currentHmd;
  }
  else
  {
    delta = currentHmd * zeroHmd_.transpose();
  }
  const Eigen::Matrix3d mappedDelta = mapRotationDeltaToRobot(delta);
  const Eigen::Matrix3d correctedDelta = applyHeadRotationAxisMode(mappedDelta, zeroRobot_.rotation());
  if(headRotationAxisMode_ == 3)
  {
    // correctedDelta 已在机器人头部零点的局部坐标中表达，因此在零点姿态右侧组合。
    target.rotation() = zeroRobot_.rotation() * correctedDelta;
  }
  else
  {
    target.rotation() = correctedDelta * zeroRobot_.rotation();
  }
  commandTarget(ctl, target);

  output("OK");
  return true;
}

void ViveHeadBridge::teardown(mc_control::fsm::Controller & ctl)
{
  ctl.gui()->removeElements(this);
  if(ctl.datastore().has(holdKey_))
  {
    ctl.datastore().remove(holdKey_);
  }
  hmdSub_.reset();
  node_.reset();
  if(ownsRclcpp_)
  {
    rclcpp::shutdown();
  }
}

void ViveHeadBridge::onHmd(const Tracker::SharedPtr msg)
{
  if(useExperimentDelay_)
  {
    history_.push_back({now(), *msg});
  }
  else
  {
    latest_ = *msg;
    hasData_ = msg->pose_is_valid;
  }
}

void ViveHeadBridge::onWaist(const Tracker::SharedPtr msg)
{
  if(useExperimentDelay_)
  {
    waistHistory_.push_back({now(), *msg});
  }
  else
  {
    latestWaist_ = *msg;
    hasWaistData_ = msg->pose_is_valid;
  }
}

void ViveHeadBridge::syncExperimentInput(mc_control::fsm::Controller & ctl)
{
  if(!useExperimentDelay_)
  {
    return;
  }

  experimentConditionReady_ = ctl.datastore().has(experimentConditionReadyKey_)
                              && ctl.datastore().get<bool>(experimentConditionReadyKey_);
  if(!experimentConditionReady_)
  {
    hasData_ = false;
    return;
  }

  const double requestedDelay = ctl.datastore().has(experimentDelayKey_)
                                    ? std::max(0.0, ctl.datastore().get<double>(experimentDelayKey_))
                                    : 0.0;
  const std::string requestedSession = ctl.datastore().has(experimentSessionKey_)
                                           ? ctl.datastore().get<std::string>(experimentSessionKey_)
                                           : "unknown";
  const bool newSession = requestedSession != experimentSessionId_;
  const bool delayChanged = std::abs(requestedDelay - inputDelay_) > 1e-9;
  if(!newSession && !delayChanged)
  {
    return;
  }

  inputDelay_ = requestedDelay;
  experimentSessionId_ = requestedSession;
  history_.clear();
  hasData_ = false;
  waistHistory_.clear();
  hasWaistData_ = false;

  if(newSession)
  {
    // A new hand-control session must also re-arm the head. Keep the current
    // robot target until the two menu confirmations request a fresh HMD zero.
    zeroed_ = false;
    if(task_)
    {
      zeroRobot_ = task_->target();
      task_->target(zeroRobot_);
      task_->refVelB(sva::MotionVecd::Zero());
    }
    if(ctl.datastore().has(zeroRequestKey_))
    {
      ctl.datastore().get<bool>(zeroRequestKey_) = false;
    }
  }

  mc_rtc::log::info("[{}] Experiment session {}: HMD rotation delay={:.1f}s; waiting for fresh HMD samples",
                    name(), experimentSessionId_, inputDelay_);
}

bool ViveHeadBridge::selectDelayed(std::deque<TimedTracker> & history, Tracker & out) const
{
  if(inputDelay_ <= 0.0)
  {
    out = history.back().msg;
    while(history.size() > 1)
    {
      history.pop_front();
    }
    return out.pose_is_valid;
  }

  const double targetTime = now() - inputDelay_;
  while(history.size() > 1 && history[1].time <= targetTime)
  {
    history.pop_front();
  }

  bool valid = false;
  if(history.front().time <= targetTime)
  {
    out = history.front().msg;
    valid = out.pose_is_valid;
  }

  const double oldestUseful = now() - (inputDelay_ + 2.0);
  while(history.size() > 1 && history.front().time < oldestUseful)
  {
    history.pop_front();
  }
  return valid;
}

void ViveHeadBridge::selectDelayedHmd()
{
  if(!useExperimentDelay_ || !experimentConditionReady_)
  {
    return;
  }
  // HMD 与 waist 使用同一延迟，保证“相对 waist”在延迟条件下也一致。
  if(!history_.empty())
  {
    hasData_ = selectDelayed(history_, latest_);
  }
  if(!waistHistory_.empty())
  {
    hasWaistData_ = selectDelayed(waistHistory_, latestWaist_);
  }
}

double ViveHeadBridge::now() const
{
  return node_ ? node_->now().seconds() : 0.0;
}

Eigen::Matrix3d ViveHeadBridge::viveRotation(const Tracker & msg) const
{
  Eigen::Matrix3d r;
  r << static_cast<double>(msg.pose_matrix[0]), static_cast<double>(msg.pose_matrix[1]),
      static_cast<double>(msg.pose_matrix[2]), static_cast<double>(msg.pose_matrix[4]),
      static_cast<double>(msg.pose_matrix[5]), static_cast<double>(msg.pose_matrix[6]),
      static_cast<double>(msg.pose_matrix[8]), static_cast<double>(msg.pose_matrix[9]),
      static_cast<double>(msg.pose_matrix[10]);
  return r;
}

Eigen::Matrix3d ViveHeadBridge::waistRelativeHeadDelta()
{
  // VIVE TrackingUniverseStanding：世界 Y 朝上；HMD 局部 -Z 为视线方向。
  const Eigen::Matrix3d hmd = viveRotation(latest_);
  const Eigen::Vector3d view = -hmd.col(2);
  const double horizontal = std::hypot(view.x(), view.z());
  const double elevation = std::atan2(view.y(), horizontal);

  if(hasWaistData_)
  {
    const Eigen::Quaterniond waist(viveRotation(latestWaist_));
    if(!waistZeroValid_)
    {
      // 复位时还没有 waist 数据：以第一次收到的 waist 姿态为零点。
      zeroWaist_ = waist;
      waistZeroValid_ = true;
      mc_rtc::log::warning("[{}] Waist tracker zeroed after the HMD zero", name());
    }
    // waist 自复位以来在世界坐标中的旋转，取绕竖直轴的分量（swing-twist），与 tracker 安装方向无关。
    const Eigen::Quaterniond rel = waist * zeroWaist_.conjugate();
    waistYawDelta_ = wrapAngle(2.0 * std::atan2(rel.y(), rel.w()));
  }
  // waist 暂时无数据时保持上一次的补偿值。

  if(horizontal > 0.2)
  {
    // 视线接近竖直（约 78° 以上）时水平朝向不可靠，保持上一次的 yaw。
    const double heading = std::atan2(-view.x(), -view.z()); // 向左转为正
    headYawCmd_ = wrapAngle(wrapAngle(heading - zeroHeading_) - waistYawDelta_);
  }
  headPitchCmd_ = (elevation - zeroElevation_) * headPitchGain_; // 抬头为正

  // 符号与模式 3 一致：纯 yaw → Rz(-yaw)，纯 pitch → Ry(pitch)。先 pitch 后 yaw 的组合
  // 在 zeroRobot_.rotation() * delta 的写法下对应“绕竖直轴转头 + 绕转后的水平轴点头”（云台式）。
  return (Eigen::AngleAxisd(headPitchCmd_, Eigen::Vector3d::UnitY())
          * Eigen::AngleAxisd(-headYawCmd_, Eigen::Vector3d::UnitZ()))
      .toRotationMatrix();
}

Eigen::Matrix3d ViveHeadBridge::mapRotationDeltaToRobot(const Eigen::Matrix3d & delta) const
{
  if(headRotationAxisMode_ == 2 || headRotationAxisMode_ == 3)
  {
    // 两次朝向不同的 HMD 手持校准都显示，HMD 局部坐标中的轴关系始终为：
    // 物理 yaw   主要出现在 Vive +Y/-Y；
    // 物理 pitch 主要出现在 Vive +X/-X；
    // 物理 roll  主要出现在 Vive +Z/-Z。
    // 模式 3 面向 RHPS1：头部只有 yaw/pitch 两个自由度，因此丢弃无法实现的独立 roll。
    // 模式 2 保留原来的三轴行为，作为可随时回退的稳定版本。
    Eigen::AngleAxisd aa(delta);
    Eigen::Vector3d viveRotVec = aa.angle() * aa.axis();
    Eigen::Vector3d robotRotVec(headRotationAxisMode_ == 3 ? 0.0 : viveRotVec.z(), viveRotVec.x(), -viveRotVec.y());
    // 只放大点头方向，保持现有 yaw/roll 轴映射和头部零点不变。
    robotRotVec.y() *= headPitchGain_;
    const double angle = robotRotVec.norm();
    if(angle < 1e-9)
    {
      return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, robotRotVec / angle).toRotationMatrix();
  }

  Eigen::Matrix3d viveToRobot;
  // 头显坐标系和机器人头部任务坐标系方向不同，这里把相对旋转换到机器人坐标。
  viveToRobot << 0, 0, -1, -1, 0, 0, 0, 1, 0;
  return viveToRobot * delta.transpose() * viveToRobot.transpose();
}

Eigen::Matrix3d ViveHeadBridge::applyHeadRotationAxisMode(const Eigen::Matrix3d & mappedDelta,
                                                          const Eigen::Matrix3d & zeroRobotRotation) const
{
  if(headRotationAxisMode_ == 1)
  {
    // 现场观察：头部 yaw 已正确，但 pitch 和 roll 互换。
    // 这个交换必须在机器人头部零点坐标系里做；在世界坐标里交换会交换错可见轴。
    const Eigen::Matrix3d localDelta = zeroRobotRotation.transpose() * mappedDelta * zeroRobotRotation;
    const Eigen::Vector3d ypr = localDelta.eulerAngles(2, 1, 0);
    const Eigen::AngleAxisd yaw(ypr.x(), Eigen::Vector3d::UnitZ());
    const Eigen::AngleAxisd pitch(ypr.z(), Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd roll(ypr.y(), Eigen::Vector3d::UnitX());
    const Eigen::Matrix3d correctedLocalDelta = (yaw * pitch * roll).toRotationMatrix();
    return zeroRobotRotation * correctedLocalDelta * zeroRobotRotation.transpose();
  }
  return mappedDelta;
}

void ViveHeadBridge::holdTarget(mc_control::fsm::Controller & ctl)
{
  wasDriving_ = false;
  resumeStart_ = -1.0;
  if(!task_)
  {
    return;
  }
  if(holdValid_ && ctl.datastore().has(holdKey_))
  {
    task_->target(ctl.datastore().get<sva::PTransformd>(holdKey_));
  }
  task_->targetVel(sva::MotionVecd::Zero());
}

void ViveHeadBridge::commandTarget(mc_control::fsm::Controller & ctl, sva::PTransformd target)
{
  const bool haveHold = holdValid_ && ctl.datastore().has(holdKey_);
  if(!wasDriving_ && haveHold && resumeBlendDuration_ > 0.0)
  {
    // 继续控制时从保持姿态平滑过渡到当前 HMD 指令，避免暂停期间转过头造成跳变。
    resumeFrom_ = ctl.datastore().get<sva::PTransformd>(holdKey_);
    resumeStart_ = now();
  }
  wasDriving_ = true;
  if(resumeStart_ >= 0.0)
  {
    const double ratio = std::clamp((now() - resumeStart_) / resumeBlendDuration_, 0.0, 1.0);
    const double smooth = ratio * ratio * (3.0 - 2.0 * ratio);
    target = sva::interpolate(resumeFrom_, target, smooth);
    if(ratio >= 1.0)
    {
      resumeStart_ = -1.0;
    }
  }
  task_->target(target);
  task_->refVelB(sva::MotionVecd::Zero());
  if(ctl.datastore().has(holdKey_))
  {
    ctl.datastore().get<sva::PTransformd>(holdKey_) = target;
    holdValid_ = true;
  }
}

void ViveHeadBridge::setZero()
{
  if(!hasData_ || !task_)
  {
    mc_rtc::log::warning("[{}] Cannot zero head, data {}, task {}", name(), hasData_, static_cast<bool>(task_));
    return;
  }
  zeroHmd_ = viveRotation(latest_);
  zeroRobot_ = task_->target();
  zeroed_ = true;
  const Eigen::Vector3d view = -zeroHmd_.col(2);
  zeroHeading_ = std::atan2(-view.x(), -view.z());
  zeroElevation_ = std::atan2(view.y(), std::hypot(view.x(), view.z()));
  waistZeroValid_ = hasWaistData_;
  if(hasWaistData_)
  {
    zeroWaist_ = Eigen::Quaterniond(viveRotation(latestWaist_));
  }
  headYawCmd_ = 0.0;
  headPitchCmd_ = 0.0;
  waistYawDelta_ = 0.0;
  mc_rtc::log::success("[{}] Zeroed HMD/head orientation", name());
}

EXPORT_SINGLE_STATE("ViveHeadBridge", ViveHeadBridge)
