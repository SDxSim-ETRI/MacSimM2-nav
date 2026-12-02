/**
 * @file joint_state_sensor.hpp
 * @brief Joint state sensor for publishing qpos data at 100Hz
 *
 * @date 2026-07-28
 * @license BSD 3-Clause License
 *
 * This sensor publishes all joint positions (qpos) from MuJoCo simulation
 * as a Float64MultiArray at 100Hz for consumption by Unreal Engine or other
 * front-end renderers.
 */

/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license
 *
 * Written by SHO.LEE on 2026-07-28: 신규 파일 — MuJoCo qpos 를 100Hz Float64MultiArray 로 발행하는 센서
 *     인터페이스
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <mujoco/mujoco.h>

namespace mujoco_ros2_control {

using JointStatePublisher = realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>;

/**
 * @class JointStateSensor
 * @brief Publishes MuJoCo joint positions (qpos) at high frequency
 */
class JointStateSensor {
public:
    /**
     * @brief Constructor
     * @param nh ROS2 node handle
     * @param model MuJoCo model pointer
     * @param data MuJoCo data pointer
     * @param frequency Publishing frequency in Hz (default: 100)
     */
    JointStateSensor(
        rclcpp::Node::SharedPtr nh, 
        mjModel* model, 
        mjData* data,
        double frequency = 100.0
    );

    /**
     * @brief Update and publish joint states
     * Called by the timer at the specified frequency
     */
    void update();

private:
    rclcpp::Node::SharedPtr nh_;
    mjModel* mujoco_model_;
    mjData* mujoco_data_;
    
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_;
    std::unique_ptr<JointStatePublisher> joint_state_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    int num_positions_;  // Size of qpos array (nq)
    double frequency_;
};

} // namespace mujoco_ros2_control
