/**
 * @file joint_state_sensor.cpp
 * @brief Implementation of Joint State Sensor
 *
 * @date 2026-07-28
 * @license BSD 3-Clause License
 */

/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license
 *
 * Written by SHO.LEE on 2026-07-28: 신규 파일 — MuJoCo qpos 를 100Hz Float64MultiArray 로 발행하는 센서 구현
 */

#include "mujoco_ros2_control/joint_state_sensor.hpp"

namespace mujoco_ros2_control {

JointStateSensor::JointStateSensor(
    rclcpp::Node::SharedPtr nh, 
    mjModel* model, 
    mjData* data,
    double frequency)
    : nh_(nh), 
      mujoco_model_(model), 
      mujoco_data_(data),
      frequency_(frequency)
{
    // Get the number of generalized coordinates (qpos size)
    num_positions_ = mujoco_model_->nq;
    
    RCLCPP_INFO(nh_->get_logger(), 
        "Initializing Joint State Sensor: %d positions at %.1f Hz", 
        num_positions_, frequency_);
    
    // Create publisher for joint positions (qpos array)
    // Topic: /mujoco/joint_qpos
    publisher_ = nh_->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/mujoco/joint_qpos", 
        rclcpp::QoS(10).reliable()
    );
    
    joint_state_publisher_ = std::make_unique<JointStatePublisher>(publisher_);
    
    // Pre-allocate array size for efficiency
    joint_state_publisher_->lock();
    joint_state_publisher_->msg_.data.resize(num_positions_);
    joint_state_publisher_->unlock();
    
    // Create timer for high-frequency publishing
    // For 100Hz: period = 10ms
    auto period_ms = std::chrono::duration<double, std::milli>(1000.0 / frequency_);
    timer_ = nh_->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period_ms),
        std::bind(&JointStateSensor::update, this)
    );
    
    RCLCPP_INFO(nh_->get_logger(), 
        "Joint State Sensor ready - publishing on /mujoco/joint_qpos");
}

void JointStateSensor::update() {
    // Try to acquire lock for realtime-safe publishing
    if (joint_state_publisher_->trylock()) {
        // Copy all joint positions from MuJoCo qpos
        // qpos contains all generalized coordinates (joints + free bodies)
        for (int i = 0; i < num_positions_; ++i) {
            joint_state_publisher_->msg_.data[i] = mujoco_data_->qpos[i];
        }
        
        // Publish without blocking
        joint_state_publisher_->unlockAndPublish();
    }
    // If lock fails, skip this update cycle (better than blocking)
}

} // namespace mujoco_ros2_control
