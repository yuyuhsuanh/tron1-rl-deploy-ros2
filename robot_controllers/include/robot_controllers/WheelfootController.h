// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#ifndef _LIMX_POINTFOOT_CONTROLLER_H_
#define _LIMX_POINTFOOT_CONTROLLER_H_

#include <onnxruntime_cxx_api.h>
#include <atomic>
#include <vector>
#include <Eigen/Geometry>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "robot_controllers/ControllerBase.h"
#include "limxsdk/pointfoot.h"

namespace robot_controllers {
/**
 * @brief Class representing the WheelfootController.
 */
class CONTROLLER_INTERFACE_PUBLIC WheelfootController : public robot_controllers::ControllerBase {
public:
  WheelfootController();

  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  bool onInit() override;
  void onUpdate() override;
  void onStart() override;
  void onStop() override;

  // Enumeration for controller modes
  enum class Mode : uint8_t {
    STAND,    // Stand mode: one-shot open-loop ramp to standing pose
    BALANCE,  // Balance mode: legs locked, wheels close the loop on pitch
    WALK,     // Walk mode
  };

private:
  // Load RL configuration settings
  bool loadRLCfg();

  // Load the model for the controller
  bool loadModel();

  // Compute actions for the controller
  void computeActions();

  // Compute observations for the controller
  void computeObservation();

  // Handle walk mode
  void handleWalkMode();

  // Handle stand mode
  void handleStandMode();

  // Handle balance mode: legs locked at balanceJointAngles_, wheels LQR on pitch + wheel position
  void handleBalanceMode();

  // Pitch/roll angle and pitch rate of the base, same convention as computeObservation()'s IMU math
  void computeBasePitchAndRate(double &pitch, double &pitchRate, double &roll);

  // Real fall check from IMU pitch/roll, not a timer: true once either exceeds its threshold.
  bool isFallen(double pitch, double roll);

  // Switches mode_, logging the transition and doing any entry bookkeeping (e.g. resetting the
  // balance timer/wheel baseline when entering BALANCE). See docs/superpowers/specs/
  // 2026-12-16-balance-walk-switch-interface-design.md
  void setMode(Mode newMode);
  static const char *modeName(Mode m);

  // Processes a pending /set_locomotion_enabled request (if any) against the rules in the design
  // doc above, writing the result the service callback is polling for. Called once per onUpdate().
  void processModeRequest();

  // Service callback for /set_locomotion_enabled (std_srvs/SetBool). Runs on locomotion_mode_node_'s
  // thread, not the realtime control loop; see processModeRequest() for the handshake.
  void setLocomotionEnabledCallback(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                     std::shared_ptr<std_srvs::srv::SetBool::Response> response);

  // Compute encoder for the controller
  void computeEncoder();

  // Callback function for command velocity
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  // Get the robot configuration
  RobotCfg &getRobotCfg() { return robotCfg_; }

private:
  double loopFrequency_; // Control Frequency

  int64_t loopCount_;       // Loop count
  vector3_t commands_;      // Command vector
  vector3_t scaled_commands_; // Scaled command vector

  RobotCfg robotCfg_; // Robot configuration

  Mode mode_; // Controller mode

  // File path for policy model
  std::string policyFilePath_;

  std::shared_ptr<Ort::Env> onnxEnvPrt_; // Shared pointer to ONNX environment

  // ONNX session pointers
  std::unique_ptr<Ort::Session> policySessionPtr_;
  std::unique_ptr<Ort::Session> encoderSessionPtr_;

  // Names and shapes of inputs and outputs for ONNX sessions
  std::vector<std::vector<int64_t>> policyInputShapes_;
  std::vector<std::vector<int64_t>> policyOutputShapes_;
  std::vector<const char *> policyInputNames_;
  std::vector<const char *> policyOutputNames_;

  std::vector<std::vector<int64_t>> encoderInputShapes_;
  std::vector<std::vector<int64_t>> encoderOutputShapes_;
  std::vector<const char *> encoderInputNames_;
  std::vector<const char *> encoderOutputNames_;

  std::vector<tensor_element_t> proprioHistoryVector_;
  Eigen::Matrix<tensor_element_t, Eigen::Dynamic, 1> proprioHistoryBuffer_;

  vector3_t baseLinVel_; // Base linear velocity
  vector3_t basePosition_; // Base position
  vector_t lastActions_; // Last actions

  int actionsSize_; // Size of actions
  int observationSize_; // Size of observations
  double imuOrientationOffset_[3]; // IMU orientation offset

  std::vector<tensor_element_t> actions_; // Actions
  std::vector<tensor_element_t> observations_; // Observations
  int obsHistoryLength_; // Size of history observations
  int encoderInputSize_, encoderOutputSize_; // Input and output size of encoder

  vector_t defaultJointAngles_; // Default joint angles
  vector_t initJointAngles_;    // RL observation and action reference
  vector_t balanceJointAngles_;
  std::vector<tensor_element_t> encoderOut_;  // Encoder
  
  double gait_index_{0.0};
  bool isfirstRecObs_{true};

  double standDuration_;      // Standing duration

  // Declaration of the subscription to the geometry_msgs::msg::Twist topic.
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  std::shared_ptr<rclcpp::Node> cmd_vel_node_;

  double wheelJointDamping_, wheelJointTorqueLimit_, ankleJointDamping_, ankleJointTorqueLimit_;
  std::vector<int> jointPosIdxs_;

  // Balance mode gains (pitch PD + wheel position/velocity PD) and the admission rule for WALK.
  double balanceTorqueLimit_{10.0};
  double balancePitchReference_{0.0};  // radians
  double balanceKpPitch_{20.0}, balanceKdPitch_{2.0}, balanceKpPos_{5.0}, balanceKdPos_{2.0};
  // Leg-lock gains used by STAND and BALANCE.
  // Separate from controlCfg.stiffness/damping, which WALK's RL-policy action clamp also
  // depends on -- the default 42/2.5 there is soft enough that the stance visibly sags
  // under the wheels' balance torque, feeding a disturbance the balance law never sees.
  double legLockStiffness_{150.0}, legLockDamping_{10.0};
  double minBalanceDuration_{5.0};
  int64_t balanceEnteredLoopCount_{0};
  double balanceEnteredWheelPosL_{0.0}, balanceEnteredWheelPosR_{0.0};
  // Fall detection: IMU pitch/roll past these is "fallen", not just "a timer ran out". A fall
  // anywhere during BALANCE resets balanceEnteredLoopCount_, so min_balance_duration measures
  // time-since-last-fall, not time-since-mode-entry.
  double fallPitchThresholdDeg_{25.0}, fallRollThresholdDeg_{25.0};

  // /set_locomotion_enabled (std_srvs/SetBool) and its cross-thread request/result handshake.
  // The service thread posts a request and polls for a matching result; onUpdate() (the realtime
  // loop) is the only writer of mode_/balanceEnteredLoopCount_ and is what actually decides the
  // outcome, once per cycle, in processModeRequest(). See docs/superpowers/specs/
  // 2026-12-16-balance-walk-switch-interface-design.md for the full contract.
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_locomotion_enabled_srv_;
  std::shared_ptr<rclcpp::Node> locomotion_mode_node_;
  std::atomic<uint64_t> requestSeq_{0};
  std::atomic<bool> requestWantWalk_{false};
  std::atomic<uint64_t> resultSeq_{0};
  std::atomic<bool> resultSuccess_{false};
  std::atomic<int> resultReasonCode_{0};    // 0=none, 1=still in STAND, 2=balance not held long enough
  std::atomic<double> resultElapsed_{0.0};
};

} // namespace robot_controllers

#endif //_LIMX_POINTFOOT_CONTROLLER_H_
