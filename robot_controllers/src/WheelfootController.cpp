// Copyright information
//
// © [2024] LimX Dynamics Technology Co., Ltd. All rights reserved.

#include "robot_controllers/WheelfootController.h"

#include "controller_interface/helpers.hpp"
#include <algorithm>
#include <cmath>

namespace robot_controllers
{
  WheelfootController::WheelfootController()
  {
  }

  controller_interface::InterfaceConfiguration WheelfootController::command_interface_configuration() const
  {
    auto config = ControllerBase::command_interface_configuration();
    config.names.push_back("locomotion/mode");
    return config;
  }

  controller_interface::InterfaceConfiguration WheelfootController::state_interface_configuration() const
  {
    auto config = ControllerBase::state_interface_configuration();
    config.names.push_back("locomotion/balance_cmd_scale");
    return config;
  }

  bool WheelfootController::onInit()
  {
    if (!loadRLCfg())
    {
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Error in loadRLCfg");
      return false;
    }
    if (!loadModel())
    {
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Error in loadModel");
      return false;
    }

    auto &initState = robotCfg_.initState;

    initJointAngles_.resize(initState.size());

    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      initJointAngles_(i) = initState[jointNames_[i]];
    }

    defaultJointAngles_.resize(jointNames_.size());

    // Create a shared pointer to a ROS 2 node named "cmd_vel_node".
    cmd_vel_node_ = std::make_shared<rclcpp::Node>("cmd_vel_node");

    // Create a subscription to the geometry_msgs::msg::Twist topic ("/cmd_vel").
    cmd_vel_sub_ = cmd_vel_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, std::bind(&WheelfootController::cmdVelCallback, this, std::placeholders::_1));

    // Spin the cmd_vel_node_ in a separate thread to handle message callbacks.
    std::thread cmd_vel_node_spin_thid([this]()
                                       { rclcpp::spin(cmd_vel_node_); });
    cmd_vel_node_spin_thid.detach();

    locomotion_mode_node_ = std::make_shared<rclcpp::Node>("locomotion_mode_node");
    set_mode_srv_ = locomotion_mode_node_->create_service<SetMode>(
        "/set_mode", std::bind(&WheelfootController::setModeCallback, this, std::placeholders::_1, std::placeholders::_2));
    std::thread locomotion_mode_node_spin_thid([this]()
                                                { rclcpp::spin(locomotion_mode_node_); });
    locomotion_mode_node_spin_thid.detach();

    return true;
  }

  void WheelfootController::onStart()
  {
    resetStandRamp();
    mode_ = Mode::STAND;
    RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Controller activated in STAND");
  }

  void WheelfootController::resetStandRamp()
  {
    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      defaultJointAngles_[i] = this->getJointStateValue(jointNames_[i], "position");
    }

    loopCount_ = 0;
  }

  void WheelfootController::onUpdate()
  {
    processModeRequest();
    setJointCommandValue("locomotion", "mode", static_cast<double>(mode_));

    switch (mode_)
    {
    case Mode::ZERO_TORQUE:
      for (const auto &joint : jointNames_)
      {
        for (const auto *field : {"position", "velocity", "kp", "kd", "effort", "mode"})
          setJointCommandValue(joint, field, 0.0);
      }
      break;
    case Mode::STAND:
      handleStandMode();
      break;
    case Mode::BALANCE:
      handleBalanceMode();
      break;
    case Mode::WALK:
      handleWalkMode();
      break;
    }

    loopCount_++;
  }

  void WheelfootController::onStop()
  {
    setJointCommandValue("locomotion", "mode", SetMode::Response::UNKNOWN);
  }

  // Handle walking mode
  void WheelfootController::handleWalkMode()
  {
    TicToc dida;
    // Compute observation & actions
    if (robotCfg_.controlCfg.decimation == 0)
    {
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Error robotCfg_.controlCfg.decimation");
      return;
    }

    if (loopCount_ % robotCfg_.controlCfg.decimation == 0)
    {
      computeObservation();
      computeEncoder();
      computeActions();

      // Limit action range
      double actionMin = -robotCfg_.rlCfg.clipActions;
      double actionMax = robotCfg_.rlCfg.clipActions;
      std::transform(actions_.begin(), actions_.end(), actions_.begin(),
                     [actionMin, actionMax](double x)
                     { return std::max(actionMin, std::min(actionMax, x)); });
    }

    // Set action
    vector_t jointPos(jointNames_.size()), jointVel(jointNames_.size());
    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      jointPos(i) = this->getJointStateValue(jointNames_[i], "position");
      jointVel(i) = this->getJointStateValue(jointNames_[i], "velocity");
    }
    int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      if (i != wheel_L_idx && i != wheel_R_idx) // not wheel
      {
        double actionMin =
            jointPos(i) - initJointAngles_(i, 0) +
            (robotCfg_.controlCfg.damping * jointVel(i) - robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
        double actionMax =
            jointPos(i) - initJointAngles_(i, 0) +
            (robotCfg_.controlCfg.damping * jointVel(i) + robotCfg_.controlCfg.user_torque_limit) / robotCfg_.controlCfg.stiffness;
        actions_[i] = std::max(actionMin / robotCfg_.controlCfg.action_scale_pos,
                               std::min(actionMax / robotCfg_.controlCfg.action_scale_pos, (double)actions_[i]));
        double pos_des = actions_[i] * robotCfg_.controlCfg.action_scale_pos + initJointAngles_(i, 0);

        this->setJointCommandValue(jointNames_[i], "position", pos_des);
        this->setJointCommandValue(jointNames_[i], "velocity", 0);
        this->setJointCommandValue(jointNames_[i], "kp", robotCfg_.controlCfg.stiffness);
        this->setJointCommandValue(jointNames_[i], "kd", robotCfg_.controlCfg.damping);
        this->setJointCommandValue(jointNames_[i], "effort", 0);
        this->setJointCommandValue(jointNames_[i], "mode", 2);

        lastActions_(i, 0) = actions_[i];
      }
      else
      {
        double actionMin = (jointVel(i) - wheelJointTorqueLimit_ / wheelJointDamping_);
        double actionMax = (jointVel(i) + wheelJointTorqueLimit_ / wheelJointDamping_);
        lastActions_(i, 0) = actions_[i];
        actions_[i] = std::max(actionMin / wheelJointDamping_,
                               std::min(actionMax / wheelJointDamping_, (double)actions_[i]));
        double velocity_des = actions_[i] * wheelJointDamping_;

        this->setJointCommandValue(jointNames_[i], "position", 0);
        this->setJointCommandValue(jointNames_[i], "velocity", velocity_des);
        this->setJointCommandValue(jointNames_[i], "kp", 0);
        this->setJointCommandValue(jointNames_[i], "kd", wheelJointDamping_);
        this->setJointCommandValue(jointNames_[i], "effort", 0);
        this->setJointCommandValue(jointNames_[i], "mode", 2);
      }
    }
  }

  // Handle standing mode
  void WheelfootController::handleStandMode()
  {
    int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
    const double t = std::min(1.0, loopCount_ / (standDuration_ * loopFrequency_));
    // Quintic interpolation starts and ends with zero target velocity and acceleration.
    const double blend = t * t * t * (10.0 + t * (6.0 * t - 15.0));
    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      if (i != wheel_L_idx && i != wheel_R_idx) { // not wheel
        double pos_des = defaultJointAngles_[i] * (1 - blend) + balanceJointAngles_[i] * blend;
        this->setJointCommandValue(jointNames_[i], "position", pos_des);
        this->setJointCommandValue(jointNames_[i], "velocity", 0);
        // Same leg-lock gains as BALANCE, not controlCfg.stiffness/damping -- this ramp hands
        // straight off into BALANCE, so the stance should already be rigid at that gain by then.
        this->setJointCommandValue(jointNames_[i], "kp", legLockStiffness_);
        this->setJointCommandValue(jointNames_[i], "kd", legLockDamping_);
        this->setJointCommandValue(jointNames_[i], "effort", 0);
        this->setJointCommandValue(jointNames_[i], "mode", 2);
      }
      else
      {
        this->setJointCommandValue(jointNames_[i], "position", 0);
        this->setJointCommandValue(jointNames_[i], "velocity", 0);
        this->setJointCommandValue(jointNames_[i], "kp", 0);
        this->setJointCommandValue(jointNames_[i], "kd", 0);
        this->setJointCommandValue(jointNames_[i], "effort", 0);
        this->setJointCommandValue(jointNames_[i], "mode", 2);
      }
    }
  }

  // Pitch angle and pitch rate of the base, same IMU math as computeObservation() but without the
  // RL observation bookkeeping (history buffer, gait clock, etc.) balance mode doesn't need.
  void WheelfootController::computeBasePitchAndRate(double &pitch, double &pitchRate, double &roll)
  {
    Eigen::Quaterniond q_wi;
    q_wi.coeffs()(0) = this->getSensorValue("imu", "orientation_x");
    q_wi.coeffs()(1) = this->getSensorValue("imu", "orientation_y");
    q_wi.coeffs()(2) = this->getSensorValue("imu", "orientation_z");
    q_wi.coeffs()(3) = this->getSensorValue("imu", "orientation_w");
    vector3_t zyx = quatToZyx(q_wi);
    pitch = zyx(1);
    roll = zyx(2);

    vector3_t baseAngVel(this->getSensorValue("imu", "angular_velocity_x"),
                         this->getSensorValue("imu", "angular_velocity_y"),
                         this->getSensorValue("imu", "angular_velocity_z"));
    vector3_t _zyx(imuOrientationOffset_[0], imuOrientationOffset_[1], imuOrientationOffset_[2]);
    matrix_t rot = getRotationMatrixFromZyxEulerAngles(_zyx);
    baseAngVel = rot * baseAngVel;
    pitchRate = baseAngVel(1);
  }

  // Real fall check, not a timer: BALANCE only counts as "held" while this is false.
  bool WheelfootController::isFallen(double pitch, double roll)
  {
    double pitchDeg = std::abs(pitch) * 180.0 / M_PI;
    double rollDeg = std::abs(roll) * 180.0 / M_PI;
    return pitchDeg > fallPitchThresholdDeg_ || rollDeg > fallRollThresholdDeg_;
  }

  // Legs locked at balanceJointAngles_ (same gains as STAND); wheels
  // driven directly by torque from a full-state LQR law (pitch, pitch rate, wheel position and
  // velocity relative to where BALANCE was entered). Velocity-mode PD on the wheels (tried first)
  // adds an inner velocity-tracking lag on top of the pitch dynamics that destabilized every gain
  // tried in sim; commanding effort directly removes that lag. See design doc for the linearized
  // model this is derived from.
  void WheelfootController::handleBalanceMode()
  {
    double pitch, pitchRate, roll;
    computeBasePitchAndRate(pitch, pitchRate, roll);

    // A fall anywhere during the hold restarts the clock -- min_balance_duration otherwise is
    // just a timer with no idea whether the robot was actually upright for that stretch.
    if (isFallen(pitch, roll))
    {
      balanceEnteredLoopCount_ = loopCount_;
    }

    int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
    double wheelPosL = this->getJointStateValue(jointNames_[wheel_L_idx], "position");
    double wheelPosR = this->getJointStateValue(jointNames_[wheel_R_idx], "position");
    double wheelVelL = this->getJointStateValue(jointNames_[wheel_L_idx], "velocity");
    double wheelVelR = this->getJointStateValue(jointNames_[wheel_R_idx], "velocity");

    double posError = 0.5 * ((wheelPosL - balanceEnteredWheelPosL_) + (wheelPosR - balanceEnteredWheelPosR_));
    double vel = 0.5 * (wheelVelL + wheelVelR);

    // Combined (both-wheel) torque from LQR state feedback; split evenly per wheel. All terms
    // carry the same sign -- this is not a PD-style "subtract the error" law, it's -Kx for the
    // coupled cart+pendulum state, and the LQR solve is what fixes the actual signs/magnitudes.
    double uCombined = balanceKpPitch_ * (pitch - balancePitchReference_) + balanceKdPitch_ * pitchRate
                      + balanceKpPos_ * posError + balanceKdPos_ * vel;
    const double scaledTorque = 0.5 * uCombined * getJointStateValue("locomotion", "balance_cmd_scale");
    const double tauEach = std::isfinite(scaledTorque)
        ? std::clamp(scaledTorque, -balanceTorqueLimit_, balanceTorqueLimit_) : 0.0;

    for (size_t i = 0; i < jointNames_.size(); i++)
    {
      if ((int)i == wheel_L_idx || (int)i == wheel_R_idx)
      {
        this->setJointCommandValue(jointNames_[i], "position", 0);
        this->setJointCommandValue(jointNames_[i], "velocity", 0);
        this->setJointCommandValue(jointNames_[i], "kp", 0);
        this->setJointCommandValue(jointNames_[i], "kd", 0);
        this->setJointCommandValue(jointNames_[i], "effort", tauEach);
        this->setJointCommandValue(jointNames_[i], "mode", 2);
      }
      else
      {
        this->setJointCommandValue(jointNames_[i], "position", balanceJointAngles_[i]);
        this->setJointCommandValue(jointNames_[i], "velocity", 0);
        this->setJointCommandValue(jointNames_[i], "kp", legLockStiffness_);
        this->setJointCommandValue(jointNames_[i], "kd", legLockDamping_);
        this->setJointCommandValue(jointNames_[i], "effort", 0);
        this->setJointCommandValue(jointNames_[i], "mode", 2);
      }
    }

    // Tuning telemetry, ~2 Hz at the usual 500 Hz loop.
    if (loopCount_ % 250 == 0)
    {
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"),
                  "BALANCE pitch=%.2fdeg roll=%.2fdeg rate=%.2f posErr=%.3f vel=%.3f tau_each=%.3f fallen=%d",
                  pitch * 180.0 / M_PI, roll * 180.0 / M_PI, pitchRate, posError, vel, tauEach, isFallen(pitch, roll));
    }
  }

  const char *WheelfootController::modeName(Mode m)
  {
    switch (m)
    {
    case Mode::ZERO_TORQUE: return "ZERO_TORQUE";
    case Mode::STAND: return "STAND";
    case Mode::BALANCE: return "BALANCE";
    case Mode::WALK: return "WALK";
    }
    return "?";
  }

  void WheelfootController::setMode(Mode newMode)
  {
    RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "mode changed: %s -> %s", modeName(mode_), modeName(newMode));
    if (mode_ == Mode::ZERO_TORQUE && newMode == Mode::STAND)
      resetStandRamp();
    if (newMode == Mode::BALANCE)
    {
      balanceEnteredLoopCount_ = loopCount_;
      int wheel_L_idx = rl_type_ == "isaacgym" ? 3 : 6, wheel_R_idx = 7;
      balanceEnteredWheelPosL_ = this->getJointStateValue(jointNames_[wheel_L_idx], "position");
      balanceEnteredWheelPosR_ = this->getJointStateValue(jointNames_[wheel_R_idx], "position");
    }
    mode_ = newMode;
  }

  void WheelfootController::processModeRequest()
  {
    int target = pendingMode_.load();
    if (target < 0 || !pendingMode_.compare_exchange_strong(target, PROCESSING))
      return;

    resultError_ = nullptr;
    if (target > SetMode::Request::ZERO_TORQUE)
      resultError_ = "Unknown mode";
    else if (target == SetMode::Request::ZERO_TORQUE && mode_ != Mode::ZERO_TORQUE)
      setMode(Mode::ZERO_TORQUE);
    else if (target != static_cast<int>(mode_))
    {
      const Mode next = static_cast<Mode>(target);
      if (mode_ == Mode::ZERO_TORQUE && next != Mode::STAND)
        resultError_ = "ZERO_TORQUE can only exit to STAND";
      else if (mode_ != Mode::ZERO_TORQUE && mode_ != Mode::BALANCE && next != Mode::BALANCE)
        resultError_ = "Transition requires BALANCE";
      else if (mode_ == Mode::STAND && loopCount_ < standDuration_ * loopFrequency_)
        resultError_ = "STAND ramp still in progress";
      else if (next == Mode::WALK)
      {
        resultElapsed_ = static_cast<double>(loopCount_ - balanceEnteredLoopCount_) / loopFrequency_;
        if (resultElapsed_ < minBalanceDuration_)
          resultError_ = "BALANCE hold too short";
      }
      if (!resultError_)
        setMode(next);
    }
    resultMode_ = mode_;
    pendingMode_.store(IDLE);
  }

  void WheelfootController::setModeCallback(
      const std::shared_ptr<SetMode::Request> request,
      std::shared_ptr<SetMode::Response> response)
  {
    response->current_mode = SetMode::Response::UNKNOWN;
    int expected = IDLE;
    if (!pendingMode_.compare_exchange_strong(expected, request->mode))
    {
      response->message = "Previous mode request still processing";
      return;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (pendingMode_.load() != IDLE)
    {
      if (std::chrono::steady_clock::now() > deadline)
      {
        // Cancel unclaimed requests so activation cannot replay an expired command.
        expected = request->mode;
        if (pendingMode_.compare_exchange_strong(expected, IDLE))
        {
          response->message = "Controller did not respond, request cancelled";
          return;
        }
        if (expected == PROCESSING)
        {
          response->message = "Mode change in progress, outcome unknown";
          return;
        }
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    response->current_mode = static_cast<uint8_t>(resultMode_);
    response->success = resultError_ == nullptr;
    response->message = resultError_ ? resultError_ : "OK";
    if (!response->success && request->mode == SetMode::Request::WALK && resultMode_ == Mode::BALANCE)
    {
      char buf[96];
      snprintf(buf, sizeof(buf), "Balance held for %.1fs, need %.1fs", resultElapsed_, minBalanceDuration_);
      response->message = buf;
    }
  }

  bool WheelfootController::loadModel()
  {
    // Load ONNX models for policy, encoder, and gait generator.

    std::string policyModelPath;
    std::string encoderModelPath;

    if (declareAndCheckParameter<std::string>("robot_controllers_policy_file", policyModelPath))
    {
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Failed to retrieve policy path from the parameter server!");
      return false;
    }

    if (declareAndCheckParameter<std::string>("robot_controllers_encoder_file", encoderModelPath))
    {
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Failed to retrieve encoder path from the parameter server!");
      return false;
    }

    // Create ONNX environment
    onnxEnvPrt_.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "PointFootOnnxController"));

    // Create session options
    Ort::SessionOptions sessionOptions;
    sessionOptions.SetIntraOpNumThreads(1);
    sessionOptions.SetInterOpNumThreads(1);

    Ort::AllocatorWithDefaultOptions allocator;

    // Policy session
    RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Loading policy from: %s", policyModelPath.c_str());
    policySessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPrt_, policyModelPath.c_str(), sessionOptions);
    policyInputNames_.clear();
    policyOutputNames_.clear();
    policyInputShapes_.clear();
    policyOutputShapes_.clear();
    for (size_t i = 0; i < policySessionPtr_->GetInputCount(); i++)
    {
      policyInputNames_.push_back(strdup(policySessionPtr_->GetInputNameAllocated(i, allocator).get()));
      policyInputShapes_.push_back(policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "GetInputName: %s", policySessionPtr_->GetInputNameAllocated(i, allocator).get());
      std::vector<int64_t> shape = policySessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
      std::string shapeString;
      for (size_t j = 0; j < shape.size(); ++j)
      {
        shapeString += std::to_string(shape[j]);
        if (j != shape.size() - 1)
        {
          shapeString += ", ";
        }
      }
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Shape: [%s]", shapeString.c_str());
    }
    for (size_t i = 0; i < policySessionPtr_->GetOutputCount(); i++)
    {
      policyOutputNames_.push_back(strdup(policySessionPtr_->GetOutputNameAllocated(i, allocator).get()));
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "GetOutputName: %s", policySessionPtr_->GetOutputNameAllocated(i, allocator).get());
      policyOutputShapes_.push_back(policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
      std::vector<int64_t> shape = policySessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
      std::string shapeString;
      for (size_t j = 0; j < shape.size(); ++j)
      {
        shapeString += std::to_string(shape[j]);
        if (j != shape.size() - 1)
        {
          shapeString += ", ";
        }
      }
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Shape: [%s]", shapeString.c_str());
    }

    // Encoder session
    RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Loading encoder from: %s", encoderModelPath.c_str());
    encoderSessionPtr_ = std::make_unique<Ort::Session>(*onnxEnvPrt_, encoderModelPath.c_str(), sessionOptions);
    encoderInputNames_.clear();
    encoderOutputNames_.clear();
    encoderInputShapes_.clear();
    encoderOutputShapes_.clear();
    for (size_t i = 0; i < encoderSessionPtr_->GetInputCount(); i++) {
      encoderInputNames_.push_back(strdup(encoderSessionPtr_->GetInputNameAllocated(i, allocator).get()));
      encoderInputShapes_.push_back(encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "GetInputName: %s", encoderSessionPtr_->GetInputNameAllocated(i, allocator).get());
      std::vector<int64_t> shape = encoderSessionPtr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
      std::string shapeString;
      for (size_t j = 0; j < shape.size(); ++j) {
        shapeString += std::to_string(shape[j]);
        if (j != shape.size() - 1) {
          shapeString += ", ";
        }
      }
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Shape: [%s]", shapeString.c_str());
    }
    for (size_t i = 0; i < encoderSessionPtr_->GetOutputCount(); i++) {
      encoderOutputNames_.push_back(strdup(encoderSessionPtr_->GetOutputNameAllocated(i, allocator).get()));
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "GetOutputName: %s", encoderSessionPtr_->GetOutputNameAllocated(i, allocator).get());
      encoderOutputShapes_.push_back(encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
      std::vector<int64_t> shape = encoderSessionPtr_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
      std::string shapeString;
      for (size_t j = 0; j < shape.size(); ++j) {
        shapeString += std::to_string(shape[j]);
        if (j != shape.size() - 1) {
          shapeString += ", ";
        }
      }
      RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Shape: [%s]", shapeString.c_str());
    }

    RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "Successfully loaded ONNX models!");
    return true;
  }

  // Loads the reinforcement learning configuration.
  bool WheelfootController::loadRLCfg()
  {
    auto &initState = robotCfg_.initState;
    RobotCfg::ControlCfg &controlCfg = robotCfg_.controlCfg;
    RobotCfg::RlCfg::ObsScales &obsScales = robotCfg_.rlCfg.obsScales;

    try
    {
      // Declare and check parameters
      int error = 0;
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.abad_L_Joint", initState["abad_L_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.hip_L_Joint", initState["hip_L_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.knee_L_Joint", initState["knee_L_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.abad_R_Joint", initState["abad_R_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.hip_R_Joint", initState["hip_R_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.knee_R_Joint", initState["knee_R_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.stand_mode.stand_duration", standDuration_);
      error += declareAndCheckParameter<double>("robot_hw.loop_frequency", loopFrequency_);
      if (!std::isfinite(standDuration_) || standDuration_ <= 0.0 ||
          !std::isfinite(loopFrequency_) || loopFrequency_ <= 0.0)
      {
        RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Invalid stand duration or loop frequency");
        return false;
      }
      error += declareAndCheckParameter<double>("ControllerCfg.control.stiffness", controlCfg.stiffness);
      error += declareAndCheckParameter<double>("ControllerCfg.control.damping", controlCfg.damping);
      error += declareAndCheckParameter<double>("ControllerCfg.control.action_scale_pos", controlCfg.action_scale_pos);
      error += declareAndCheckParameter<int>("ControllerCfg.control.decimation", controlCfg.decimation);
      error += declareAndCheckParameter<double>("ControllerCfg.control.user_torque_limit", controlCfg.user_torque_limit);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.clip_scales.clip_observations", robotCfg_.rlCfg.clipObs);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.clip_scales.clip_actions", robotCfg_.rlCfg.clipActions);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.obs_scales.lin_vel", obsScales.linVel);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.obs_scales.ang_vel", obsScales.angVel);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.obs_scales.dof_pos", obsScales.dofPos);
      error += declareAndCheckParameter<double>("ControllerCfg.normalization.obs_scales.dof_vel", obsScales.dofVel);
      error += declareAndCheckParameter<int>("ControllerCfg.size.actions_size", actionsSize_);
      error += declareAndCheckParameter<int>("ControllerCfg.size.observations_size", observationSize_);
      error += declareAndCheckParameter<int>("ControllerCfg.size.obs_history_length", obsHistoryLength_);
      error += declareAndCheckParameter<int>("ControllerCfg.size.encoder_output_size", encoderOutputSize_);
      error += declareAndCheckParameter<double>("ControllerCfg.imu_orientation_offset.yaw", imuOrientationOffset_[0]);
      error += declareAndCheckParameter<double>("ControllerCfg.imu_orientation_offset.pitch", imuOrientationOffset_[1]);
      error += declareAndCheckParameter<double>("ControllerCfg.imu_orientation_offset.roll", imuOrientationOffset_[2]);
      error += declareAndCheckParameter<double>("ControllerCfg.user_cmd_scales.lin_vel_x", robotCfg_.userCmdCfg.linVel_x);
      error += declareAndCheckParameter<double>("ControllerCfg.user_cmd_scales.lin_vel_y", robotCfg_.userCmdCfg.linVel_y);
      error += declareAndCheckParameter<double>("ControllerCfg.user_cmd_scales.ang_vel_yaw", robotCfg_.userCmdCfg.angVel_yaw);

      jointPosIdxs_ = rl_type_ == "isaacgym" ? std::vector<int>({0, 1, 2, 4, 5, 6}) : std::vector<int>({0, 1, 2, 3, 4, 5});
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.wheel_R_Joint", initState["wheel_R_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.init_state.default_joint_angle.wheel_L_Joint", initState["wheel_L_Joint"]);
      error += declareAndCheckParameter<double>("ControllerCfg.control.wheel_joint_damping", wheelJointDamping_);
      error += declareAndCheckParameter<double>("ControllerCfg.control.wheel_joint_torque_limit", wheelJointTorqueLimit_);

      double pitchReferenceDeg = 0.0;
      if (declareAndCheckParameter<double>("ControllerCfg.balance_mode.pitch_reference_deg", pitchReferenceDeg)
          || !std::isfinite(pitchReferenceDeg))
      {
        RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Invalid BALANCE pitch reference");
        return false;
      }
      balancePitchReference_ = pitchReferenceDeg * M_PI / 180.0;
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.kp_pitch", balanceKpPitch_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.kd_pitch", balanceKdPitch_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.kp_pos", balanceKpPos_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.kd_pos", balanceKdPos_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.min_balance_duration", minBalanceDuration_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.leg_stiffness", legLockStiffness_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.leg_damping", legLockDamping_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.fall_pitch_deg", fallPitchThresholdDeg_);
      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.fall_roll_deg", fallRollThresholdDeg_);

      error += declareAndCheckParameter<double>("ControllerCfg.balance_mode.wheel_torque_limit", balanceTorqueLimit_);
      if (!std::isfinite(balanceTorqueLimit_) || balanceTorqueLimit_ < 0.0 || balanceTorqueLimit_ > 10.0 ||
          !std::isfinite(wheelJointTorqueLimit_) || balanceTorqueLimit_ > wheelJointTorqueLimit_)
      {
        RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Invalid BALANCE wheel torque limit");
        return false;
      }

      balanceJointAngles_.setZero(jointNames_.size());
      for (int i : jointPosIdxs_)
      {
        double &angle = balanceJointAngles_[i];
        angle = initState.at(jointNames_[i]);
        if (declareAndCheckParameter<double>("ControllerCfg.balance_mode.joint_angle." + jointNames_[i], angle)
            || !std::isfinite(angle))
        {
          RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Invalid balance angle for %s", jointNames_[i].c_str());
          return false;
        }
      }

      // Log the result of parameter fetching
      if (error != 0)
      {
        RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Some parameters could not be retrieved. Number of errors: %d", error);
      }
      else
      {
        RCLCPP_INFO(rclcpp::get_logger("WheelfootController"), "All parameters retrieved successfully.");
      }

      encoderInputSize_ = obsHistoryLength_ * observationSize_;

      robotCfg_.print();

      // Resize vectors.
      actions_.resize(actionsSize_);
      observations_.resize(observationSize_);
      proprioHistoryVector_.resize(observationSize_ * obsHistoryLength_);
      encoderOut_.resize(encoderOutputSize_);
      lastActions_.resize(actionsSize_);

      // Initialize vectors.
      lastActions_.setZero();
      commands_.setZero();
      scaled_commands_.setZero();
      baseLinVel_.setZero();
      basePosition_.setZero();
    }
    catch (const std::exception &e)
    {
      // Error handling.
      RCLCPP_ERROR(rclcpp::get_logger("WheelfootController"), "Error in the ControllerCfg: %s", e.what());
      return false;
    }

    return true;
  }

  // Computes actions using the policy model.
  void WheelfootController::computeActions()
  {
    // Create input tensor object
    Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                            OrtMemType::OrtMemTypeDefault);
    std::vector<Ort::Value> inputValues;
    std::vector<tensor_element_t> combined_obs;
    for (const auto &item : encoderOut_)
    {
      combined_obs.push_back(item);
    }
    for (const auto &item : observations_)
    {
      combined_obs.push_back(item);
    }
    for (int i = 0; i < scaled_commands_.size(); i++)
    {
      combined_obs.push_back(scaled_commands_[i]);
    }
    inputValues.push_back(
        Ort::Value::CreateTensor<tensor_element_t>(memoryInfo, combined_obs.data(), combined_obs.size(),
                                                   policyInputShapes_[0].data(), policyInputShapes_[0].size()));
    // Run inference
    Ort::RunOptions runOptions;
    std::vector<Ort::Value> outputValues = policySessionPtr_->Run(runOptions, policyInputNames_.data(),
                                                                  inputValues.data(), 1, policyOutputNames_.data(),
                                                                  1);

    for (size_t i = 0; i < actionsSize_; i++)
    {
      actions_[i] = *(outputValues[0].GetTensorMutableData<tensor_element_t>() + i);
    }
  }

  void WheelfootController::computeObservation()
  {
    // Get IMU orientation
    Eigen::Quaterniond q_wi;
    q_wi.coeffs()(0) = this->getSensorValue("imu", "orientation_x");
    q_wi.coeffs()(1) = this->getSensorValue("imu", "orientation_y");
    q_wi.coeffs()(2) = this->getSensorValue("imu", "orientation_z");
    q_wi.coeffs()(3) = this->getSensorValue("imu", "orientation_w");

    // Convert quaternion to ZYX Euler angles and calculate inverse rotation matrix
    vector3_t zyx = quatToZyx(q_wi);
    matrix_t inverseRot = getRotationMatrixFromZyxEulerAngles(zyx).inverse();

    // Define gravity vector and project it to the body frame
    vector3_t gravityVector(0, 0, -1);
    vector3_t projectedGravity(inverseRot * gravityVector);

    // Get base angular velocity and apply orientation offset
    vector3_t baseAngVel(this->getSensorValue("imu", "angular_velocity_x"),
                         this->getSensorValue("imu", "angular_velocity_y"),
                         this->getSensorValue("imu", "angular_velocity_z"));

    vector3_t _zyx(imuOrientationOffset_[0], imuOrientationOffset_[1], imuOrientationOffset_[2]);
    matrix_t rot = getRotationMatrixFromZyxEulerAngles(_zyx);
    baseAngVel = rot * baseAngVel;
    projectedGravity = rot * projectedGravity;

    // Get initial state of joints
    auto &initState = robotCfg_.initState;
    vector_t jointPos(initState.size());
    vector_t jointVel(initState.size());
    for (size_t i = 0; i < jointNames_.size(); ++i)
    {
      jointPos(i) = this->getJointStateValue(jointNames_[i], "position");
      jointVel(i) = this->getJointStateValue(jointNames_[i], "velocity");
    }

    vector_t actions(lastActions_);

    // Define command scaler and observation vector
    matrix_t commandScaler = Eigen::DiagonalMatrix<double, 3>(robotCfg_.userCmdCfg.linVel_x,
                                                              robotCfg_.userCmdCfg.linVel_y,
                                                              robotCfg_.userCmdCfg.angVel_yaw);

    vector_t obs(observationSize_);
    vector3_t scaled_commands = commandScaler * commands_;

    // Populate observation vector
    vector_t jointPos_value = (jointPos - initJointAngles_) * robotCfg_.rlCfg.obsScales.dofPos;
    vector_t jointPos_input;
    jointPos_input.resize(jointPosIdxs_.size());
    for (int i = 0; i < jointPosIdxs_.size(); i++)
    {
      jointPos_input(i) = jointPos_value(jointPosIdxs_[i]);
    }

    // Populate observation vector
    obs << baseAngVel * robotCfg_.rlCfg.obsScales.angVel,
        projectedGravity,
        jointPos_input,
        jointVel * robotCfg_.rlCfg.obsScales.dofVel,
        actions;

    if (isfirstRecObs_)
    {
      int64_t inputSize = std::accumulate(encoderInputShapes_[0].begin(), encoderInputShapes_[0].end(),
                                          static_cast<int64_t>(1), std::multiplies<int64_t>());
      proprioHistoryBuffer_.resize(inputSize);
      for (size_t i = 0; i < obsHistoryLength_; i++)
      {
        proprioHistoryBuffer_.segment(i * observationSize_,
                                          observationSize_) = obs.cast<tensor_element_t>();
      }
      isfirstRecObs_ = false;
    }
    proprioHistoryBuffer_.head(proprioHistoryBuffer_.size() - observationSize_) = proprioHistoryBuffer_.tail(
        proprioHistoryBuffer_.size() - observationSize_);
    proprioHistoryBuffer_.tail(observationSize_) = obs.cast<tensor_element_t>();

    // Update observation, scaled commands, and proprioceptive history vector
    for (size_t i = 0; i < obs.size(); i++)
    {
      observations_[i] = static_cast<tensor_element_t>(obs(i));
    }
    for (size_t i = 0; i < scaled_commands_.size(); i++)
    {
      scaled_commands_[i] = static_cast<tensor_element_t>(scaled_commands(i));
    }
    for (size_t i = 0; i < proprioHistoryBuffer_.size(); i++)
    {
      proprioHistoryVector_[i] = static_cast<tensor_element_t>(proprioHistoryBuffer_(i));
    }

    // Limit observation range
    double obsMin = -robotCfg_.rlCfg.clipObs;
    double obsMax = robotCfg_.rlCfg.clipObs;
    std::transform(observations_.begin(), observations_.end(), observations_.begin(),
                   [obsMin, obsMax](double x)
                   { return std::max(obsMin, std::min(obsMax, x)); });
  }

  void WheelfootController::computeEncoder() {
    Ort::MemoryInfo memoryInfo = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator,
                                                            OrtMemType::OrtMemTypeDefault);
    std::vector<Ort::Value> inputValues;
    inputValues.push_back(Ort::Value::CreateTensor<tensor_element_t>(memoryInfo, proprioHistoryBuffer_.data(),
                                                                      proprioHistoryBuffer_.size(),
                                                                      encoderInputShapes_[0].data(),
                                                                      encoderInputShapes_[0].size()));

    Ort::RunOptions runOptions;
    std::vector<Ort::Value> outputValues =
        encoderSessionPtr_->Run(runOptions, encoderInputNames_.data(), inputValues.data(), 1,
                                encoderOutputNames_.data(), 1);
    for (int i = 0; i < encoderOutputSize_; i++)
    {
      encoderOut_[i] = *(outputValues[0].GetTensorMutableData<tensor_element_t>() + i);
    }

  }

  void WheelfootController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // Update the commands with the linear and angular velocities from the Twist message.

    // Set linear x velocity.
    commands_(0) = (msg->linear.x > 1.0 ? 1.0 : (msg->linear.x < -1.0 ? -1.0 : msg->linear.x));

    // Set linear y velocity.
    commands_(1) = (msg->linear.y > 1.0 ? 1.0 : (msg->linear.y < -1.0 ? -1.0 : msg->linear.y));

    // Set angular z velocity.
    commands_(2) = (msg->angular.z > 1.0 ? 1.0 : (msg->angular.z < -1.0 ? -1.0 : msg->angular.z));
  }

} // namespace

#include "pluginlib/class_list_macros.hpp"

// Export the class as a plugin.
PLUGINLIB_EXPORT_CLASS(robot_controllers::WheelfootController, controller_interface::ControllerInterface)
