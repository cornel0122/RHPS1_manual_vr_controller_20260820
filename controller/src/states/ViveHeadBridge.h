#pragma once

#include <mc_control/fsm/State.h>
#include <mc_tasks/TransformTask.h>
#include <rclcpp/rclcpp.hpp>
#include <vr_interface_msgs/msg/tracker.hpp>

#include <deque>
#include <memory>
#include <string>

struct ViveHeadBridge : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override;
  void start(mc_control::fsm::Controller & ctl) override;
  bool run(mc_control::fsm::Controller & ctl) override;
  void teardown(mc_control::fsm::Controller & ctl) override;

private:
  using Tracker = vr_interface_msgs::msg::Tracker;

  struct TimedTracker
  {
    double time = 0.0;
    Tracker msg;
  };

  void onHmd(const Tracker::SharedPtr msg);
  void onWaist(const Tracker::SharedPtr msg);
  void syncExperimentInput(mc_control::fsm::Controller & ctl);
  void selectDelayedHmd();
  bool selectDelayed(std::deque<TimedTracker> & history, Tracker & out) const;
  // Mode 4: heading/elevation of the HMD view direction; yaw relative to the waist tracker.
  Eigen::Matrix3d waistRelativeHeadDelta();
  double now() const;
  Eigen::Matrix3d viveRotation(const Tracker & msg) const;
  Eigen::Matrix3d mapRotationDeltaToRobot(const Eigen::Matrix3d & delta) const;
  Eigen::Matrix3d applyHeadRotationAxisMode(const Eigen::Matrix3d & mappedDelta,
                                            const Eigen::Matrix3d & zeroRobotRotation) const;
  void setZero();
  // Keep the last commanded head target (another state rewrites the same task with its start pose).
  void holdTarget(mc_control::fsm::Controller & ctl);
  void commandTarget(mc_control::fsm::Controller & ctl, sva::PTransformd target);

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<Tracker>::SharedPtr hmdSub_;
  rclcpp::Subscription<Tracker>::SharedPtr waistSub_;
  bool ownsRclcpp_ = false;

  std::string topic_ = "/hmd";
  std::string waistTopic_ = "/tracker_3";
  std::string taskName_ = "ANA::HeadRetargetingTask";
  std::string zeroRequestKey_ = "ANA::ViveHeadBridge::zero_request";
  // Held head target; the experiment reset in ViveHandBridge updates it while it moves the head.
  std::string holdKey_ = "ANA::ViveHeadBridge::hold_target";
  bool holdValid_ = false;
  bool wasDriving_ = false;
  double resumeStart_ = -1.0;
  double resumeBlendDuration_ = 1.0;
  sva::PTransformd resumeFrom_ = sva::PTransformd::Identity();
  std::string experimentDelayKey_ = "ANA::Experiment::input_delay";
  std::string experimentSessionKey_ = "ANA::Experiment::session_id";
  std::string experimentConditionReadyKey_ = "ANA::Experiment::condition_received";
  std::string experimentSessionId_ = "none";
  std::shared_ptr<mc_tasks::TransformTask> task_;

  Tracker latest_;
  std::deque<TimedTracker> history_;
  Tracker latestWaist_;
  std::deque<TimedTracker> waistHistory_;
  bool hasWaistData_ = false;
  // Mode 4 zero references (VIVE world, Y up).
  bool waistZeroValid_ = false;
  Eigen::Quaterniond zeroWaist_ = Eigen::Quaterniond::Identity();
  double zeroHeading_ = 0.0;
  double zeroElevation_ = 0.0;
  double headYawCmd_ = 0.0;
  double headPitchCmd_ = 0.0;
  double waistYawDelta_ = 0.0;
  bool hasData_ = false;
  bool zeroed_ = false;
  bool useExperimentDelay_ = false;
  bool experimentConditionReady_ = false;
  double inputDelay_ = 0.0;
  Eigen::Matrix3d zeroHmd_ = Eigen::Matrix3d::Identity();
  sva::PTransformd zeroRobot_ = sva::PTransformd::Identity();

  bool enable_ = true;
  // VIVE control modes ("both", "left", "right") in which the HMD drives the robot head.
  std::vector<std::string> headControlModes_ = {"both"};
  bool requireExternalZero_ = false;
  int headRotationAxisMode_ = 0;
  double headPitchGain_ = 1.0;
};
