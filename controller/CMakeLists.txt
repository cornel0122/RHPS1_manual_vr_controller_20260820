cmake_minimum_required(VERSION 3.5)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 17)

set(PROJECT_NAME ANAAvatarControllerRHPS1CornelVive)
set(PROJECT_DESCRIPTION "Demonstrator for the ANA XPRIZE avatar challenge")
set(PROJECT_URL "https://github.com/isri-aist/mc_ana_avatar_controller")

include(cmake/base.cmake)

project(${PROJECT_NAME} CXX)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/CMakeModules)

# 所有运行时库也安装到融合前缀，避免 mc_rtc 的下游默认行为写入系统工作区。
set(MC_RTC_HONOR_INSTALL_PREFIX ON)
find_package(mc_rtc REQUIRED)
# mc_rtc 导出的默认控制器安装目录指向系统工作区。融合版本必须完整安装到
# 自己的前缀，避免覆盖当前稳定控制器和状态库。
set(MC_CONTROLLER_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}/lib/mc_controller")
set(MC_CONTROLLER_LIBRARY_INSTALL_PREFIX "${CMAKE_INSTALL_PREFIX}/lib/mc_controller")
find_package(ForceConstrainedTransformTask REQUIRED)
find_package(mc_neuron_mocap_plugin REQUIRED)
find_package(lipm_walking_controller REQUIRED)
if(NOT TARGET mc_rtc::mc_rtc_ros)
  message(FATAL_ERROR "mc_rtc was compiled without ROS support")
endif()
find_package(3rd_party_ros REQUIRED COMPONENTS roscpp geometry_msgs)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vr_interface_msgs REQUIRED)

add_subdirectory(src)
option(BUILD_CNOID_PROJECTS "构建 Choreonoid/OpenHRP 工程" OFF)
if(BUILD_CNOID_PROJECTS)
  add_subdirectory(cnoid)
endif()
add_subdirectory(plugins)
add_subdirectory(utils)

option(
  IS_SIMULATION
  "Defines if this code is used for simulations rather than for real experiments (default is OFF)"
  FALSE)
if(IS_SIMULATION)
  set(SIM_CONF "true")
else()
  set(SIM_CONF "false")
endif()

# Sake2 variants use one active joint per gripper. They share the same operator
# mapping as LEAP: rear analog trigger controls opening and grip sends the
# grasp-confirmation event. Dedicated LEAP variants below require 16 joints.
set(AVATAR_GRIPPER_PROFILE "sake2")
set(AVATAR_GRIPPER_EXPECTED_ACTIVE_JOINTS 1)
set(AVATAR_GRIPPER_CONTROL_MODE "analog_trigger")
set(AVATAR_GRASP_NOTIFICATION_INPUT "grip")
# Sake2 trigger range (2026-12-24): released = 70 % open, fully pulled = 10 % open.
# Fully open fingers sweep too much space during teleoperation; never closing to 0 avoids
# the two finger pairs pressing on each other.
set(AVATAR_GRIPPER_OPEN_VALUE "0.70")
set(AVATAR_GRIPPER_CLOSED_VALUE "0.10")
set(AVATAR_GRIPPER_VMAX_PERCENT "0.25")
set(AVATAR_LEFT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 0.0")
set(AVATAR_RIGHT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 0.0")
set(AVATAR_HAND_ORIENTATION_CALIBRATION_GUI "false")
# 纯手动 FSM 的默认跳转：Pause 后直接进入遥操作。
set(AVATAR_MANUAL_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Manual, Auto]")
# 实验 FSM 的默认跳转：Pause 后直接进入实验遥操作（LEAP 实验版使用）。
set(AVATAR_EXPERIMENT_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Experiment, Auto]")
# 共享自主的假想手：支撑板局部坐标中的偏移 [m]（RHPS1 夹具沿 -Z 伸出）。
# 意图识别桥（手部点）与共享自主（被拉向目标的点）共用这一个值。占位值，待真机实测。
set(AVATAR_VIRTUAL_HAND_OFFSET "0.0, 0.0, -0.10")
# 纯手动遥操作中额外并行的状态（默认无）。
set(AVATAR_MANUAL_EXTRA_STATES "")

# The local calibration launcher deliberately uses the plugin-free manual
# controller even though its RobotModule contains LEAP Hands. This option lets
# that isolated MuJoCo build exercise the LEAP-only hand-frame correction while
# the normal Sake2 manual controller remains unchanged.
option(
  MUJOCO_LEAP_HAND_ORIENTATION_CALIBRATION
  "Apply the LEAP hand-frame correction to the manual variant for local MuJoCo calibration"
  OFF)

set(AVATAR_INITIAL_STATE "LIPMWalking::Initial")
set(AVATAR_INITIAL_STATE_OUTPUT "Standing")
set(AVATAR_DEMO_WALK_FSM_STATE "- ANA::WalkFSM")
set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting")
set(AVATAR_DEMO_STATE "ANA::Demo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, ANA::PrepareRHPS1ForVR, Auto]\n      - [ANA::PrepareRHPS1ForVR, OK, ${AVATAR_RETARGETTING_STATE}, Auto]")
set(AVATAR_EXTRA_CONFIG "")
set(AVATAR_PLUGINS
    "[footsteps_planner_plugin, ExternalFootstepPlannerPlugin, mocap_plugin, EmergencyButtonPlugin, FingersForceSensorsPlugin]"
)
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

# 实体 RHPS1 的纯手动 VR 版本。保留 LIPM 站立稳定器，但不进入仿真中
# 使用绝对坐标的准备轨迹，也不启动意图识别或共享自主状态。
# RHPS1 hardware is already brought to half-sitting and calibrated before
# Start MC Control. Keep that measured posture instead of asking the walking
# controller to drive to its own half-sitting target a second time.
set(AVATAR_INITIAL_STATE "ANA::ManualInitial")
set(AVATAR_INITIAL_STATE_OUTPUT "Standing")
set(AVATAR_DEMO_WALK_FSM_STATE "- ANA::WalkFSM")
set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting::Manual")
set(AVATAR_DEMO_STATE "ANA::ManualDemo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Manual, Auto]")
set(AVATAR_EXTRA_CONFIG "")
# mocap 插件仅提供旧 retargetting state 需要的兼容 datastore；实际输入来自 Vive bridge。
# EmergencyButtonPlugin 在该源码包中不是必需依赖；真机急停仍由 RHPS1 硬件安全链负责。
set(AVATAR_PLUGINS "[mocap_plugin]")
if(MUJOCO_LEAP_HAND_ORIENTATION_CALIBRATION)
  set(AVATAR_LEFT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, -90.0")
  set(AVATAR_RIGHT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 90.0")
  set(AVATAR_HAND_ORIENTATION_CALIBRATION_GUI "true")
endif()
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

# 与纯手动版本相同，只在进入遥操作前加一段启动划臂：
# 双手从身体两侧抬到桌面以上，再水平向前划到桌面上方。
# Strict：Pause 结束后等待 GUI（FSM/ANA::ManualDemoFSM）的 "Start next state"
# 才开始划臂；不需要时可用 "Force transition" 直接进入 Avatar::Retargetting::Manual。
set(AVATAR_MANUAL_FSM_TRANSITIONS
    "      - [Pause, OK, ANA::SweepHandsOverTable, Strict]\n      - [ANA::SweepHandsOverTable, OK, Avatar::Retargetting::Manual, Auto]")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_sweep.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_sweep.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

# 在启动划臂版本基础上加入静默共享自主：意图识别桥只监视、记录，不写辅助数据。
set(AVATAR_MANUAL_EXTRA_STATES "    - ANA::IntentRecognitionBridgeShadow")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_shadow.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_shadow.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")
# 在启动划臂版本基础上加入单手（右手）共享自主：意图识别桥写辅助数据，右手辅助生效。
set(AVATAR_MANUAL_EXTRA_STATES
    "    - ANA::IntentRecognitionBridgeAssist\n    - ANA::SharedAutonomyRightHandAssist")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_assist.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_manual_assist.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")
set(AVATAR_MANUAL_EXTRA_STATES "")
set(AVATAR_MANUAL_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Manual, Auto]")

# Restore the Sake2 defaults before generating the remaining non-LEAP variants.
set(AVATAR_LEFT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 0.0")
set(AVATAR_RIGHT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 0.0")
set(AVATAR_HAND_ORIENTATION_CALIBRATION_GUI "false")

# 实体 RHPS1 的四条件实验版本。Control PC 始终加载这一套 controller；
# Operator PC 通过 ROS 2 在运行时选择 0/1.5 秒延迟和辅助开/关。
set(AVATAR_INITIAL_STATE "ANA::ManualInitial")
set(AVATAR_INITIAL_STATE_OUTPUT "Standing")
set(AVATAR_DEMO_WALK_FSM_STATE "- ANA::WalkFSM")
set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting::Experiment")
set(AVATAR_DEMO_STATE "ANA::ExperimentDemo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Experiment, Auto]")
set(AVATAR_EXTRA_CONFIG "")
# Experiment input comes exclusively from ViveHandBridge. The legacy retargetting
# states only create the hand/arm tasks and no longer need a live mocap plugin.
set(AVATAR_PLUGINS "[]")
# Sake2 实验版先做启动划臂（Strict：RViz "Start next state"），复位目标即划臂后的姿态。
set(AVATAR_EXPERIMENT_FSM_TRANSITIONS
    "      - [Pause, OK, ANA::SweepHandsOverTable, Strict]\n      - [ANA::SweepHandsOverTable, OK, Avatar::Retargetting::Experiment, Auto]")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_experiment.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_experiment.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")
set(AVATAR_EXPERIMENT_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Experiment, Auto]")

set(AVATAR_INITIAL_STATE "Avatar::Initial")
set(AVATAR_INITIAL_STATE_OUTPUT "OK")
set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting::HeadPlusLeft")
set(AVATAR_DEMO_STATE "ANA::Demo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, ANA::PrepareRHPS1ForVR, Auto]\n      - [ANA::PrepareRHPS1ForVR, OK, ${AVATAR_RETARGETTING_STATE}, Auto]")
set(AVATAR_DEMO_WALK_FSM_STATE "")
set(AVATAR_EXTRA_CONFIG "")
# 工程师版 retargetting state 初始化时仍从 mocap 插件读取采样频率。
# 插件保持离线，只提供兼容 datastore；Vive bridge 才是实际目标来源。
set(AVATAR_PLUGINS "[mocap_plugin]")
# "robots: ground: module: env/ground rhps1: init_pos: translation: [0.154693,
# 0.030944, 1.052131] rotation: [0.980860, -0.080516, -0.163517, 0.068512] ")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_none.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_none.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

# Physical RHPS1 with two LEAP Hands. Arm/head retargeting, experiment delay,
# shared autonomy, pause/resume and between-trial reset remain unchanged.
# LEAPHandPlugin only transports mc_rtc gripper commands to the hardware.
# The rear analog trigger controls continuous whole-hand opening; grip sends the
# operator grasp-confirmation event without changing the hand target.
set(AVATAR_GRIPPER_PROFILE "leap")
set(AVATAR_GRIPPER_EXPECTED_ACTIVE_JOINTS 16)
set(AVATAR_GRIPPER_CONTROL_MODE "analog_trigger")
set(AVATAR_GRASP_NOTIFICATION_INPUT "grip")
# LEAP: the real hand closes towards the opposite end of the gripper range from the model
# (2026-11-24 joint test), so swap the trigger end points: released = open hand, pulled = fist.
# Also flips the built-in A/B/C/D closure direction, which uses the same pair.
set(AVATAR_GRIPPER_OPEN_VALUE "0.0")
set(AVATAR_GRIPPER_CLOSED_VALUE "1.0")
set(AVATAR_GRIPPER_VMAX_PERCENT "0.05")
# LEAP Hand visual/kinematic frames are rotated by 90 degrees around their
# local blue (+Z) axis relative to the calibrated anatomical hand frame.
# The left hand uses Rz(-90 deg). The mirrored right-hand mounting needs the
# opposite Rz(+90 deg) correction. These corrections are intentionally absent
# from every Sake2 variant.
set(AVATAR_LEFT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, -90.0")
set(AVATAR_RIGHT_HAND_ORIENTATION_OFFSET_RPY_DEG "0.0, 0.0, 90.0")
set(AVATAR_HAND_ORIENTATION_CALIBRATION_GUI "false")
set(AVATAR_INITIAL_STATE "ANA::ManualInitial")
set(AVATAR_INITIAL_STATE_OUTPUT "Standing")
set(AVATAR_DEMO_WALK_FSM_STATE "- ANA::WalkFSM")
set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting::Manual")
set(AVATAR_DEMO_STATE "ANA::ManualDemo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Manual, Auto]")
set(AVATAR_PLUGINS "[mocap_plugin, LEAPHandPlugin]")
set(AVATAR_EXTRA_CONFIG [=[
LEAPHandPlugin:
  - name: "left_leap_hand"
    usb_port: "/dev/ttyUSB0"
    robot: "rhps1"
    gripper: "l_gripper"
    simulation: false
    baudrate: 4000000
  - name: "right_leap_hand"
    usb_port: "/dev/ttyUSB1"
    robot: "rhps1"
    gripper: "r_gripper"
    simulation: false
    baudrate: 4000000
]=])
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_leap_manual.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_leap_manual.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

set(AVATAR_RETARGETTING_STATE "Avatar::Retargetting::Experiment")
set(AVATAR_DEMO_STATE "ANA::ExperimentDemo")
set(AVATAR_DEMO_FSM_TRANSITIONS
    "      - [Pause, OK, Avatar::Retargetting::Experiment, Auto]")
set(AVATAR_PLUGINS "[LEAPHandPlugin]")
configure_file(etc/ANAAvatarController.in.yaml
               "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_leap_experiment.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/${PROJECT_NAME}_leap_experiment.yaml"
        DESTINATION "${MC_CONTROLLER_INSTALL_PREFIX}/etc")

# 本机安装的 ISMPC 接口早于工程师分支；当前融合只构建实际需要的 LIPM 与无行走版本。
set(VARIANTS lipm manual manual_sweep manual_shadow manual_assist experiment none leap_manual leap_experiment)
set(ROBOTS rhps1 hrp4j hrp4cr hrp4)
foreach(VARIANT ${VARIANTS})
  if(${VARIANT} STREQUAL "lipm")
    set(CTL_SUFFIX "")
  else()
    set(CTL_SUFFIX _${VARIANT})
  endif()
  install(
    FILES "${PROJECT_SOURCE_DIR}/etc/EmergencyButtonPlugin.yaml"
    DESTINATION
      "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}/etc/${PROJECT_NAME}${CTL_SUFFIX}/plugins/"
  )
  install(
    FILES "${PROJECT_SOURCE_DIR}/etc/FingersForceSensorsPlugin.yaml"
    DESTINATION
      "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}/etc/${PROJECT_NAME}${CTL_SUFFIX}/plugins/"
  )
  install(
    FILES "${PROJECT_SOURCE_DIR}/etc/ROS.yaml"
    DESTINATION
      "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}/etc/${PROJECT_NAME}${CTL_SUFFIX}/plugins/"
  )
  foreach(ROBOT ${ROBOTS})
    install(
      FILES "${PROJECT_SOURCE_DIR}/etc/robots/${ROBOT}.yaml"
      DESTINATION
        "${MC_CONTROLLER_LIBRARY_INSTALL_PREFIX}/${PROJECT_NAME}${CTL_SUFFIX}/")
  endforeach()
endforeach()
