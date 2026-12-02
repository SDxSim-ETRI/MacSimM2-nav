/**
 * @file lidar_sensor.hpp
 * @brief This file contains the implementation of lidar sensor.
 *
 * @author GitHub Copilot
 * @date 2026
 *
 * @license BSD 3-Clause License
 * @copyright Copyright (c) 2023, DFKI GmbH
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted
 * provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions
 *    and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions
 *    and the following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of DFKI GmbH nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND
 * FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 * IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Copyright (c) 2023, DFKI GmbH
 *
 * Licensed under the BSD-3-Clause license
 *
 * [Modifications]
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 * Modified by SHO.LEE on 2026-03-19: 신규 파일 — mj_ray() 기반 LiDAR 센서 인터페이스 추가 (DFKI 센서 헤더 양식을 따름)
 */
#ifndef MUJOCO_ROS2_CONTROL_LIDAR_SENSOR_HPP
#define MUJOCO_ROS2_CONTROL_LIDAR_SENSOR_HPP

// MuJoCo header file
#include "mujoco/mujoco.h"
#include "GLFW/glfw3.h"
#include "cstdio"
#include "GL/gl.h"

// ROS header
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace mujoco_ros2_sensors {
    struct LidarSensorStruct {
        std::string sensor_name;       // Group name for all rangefinder sensors
        std::string frame_id;          // Frame ID for the laser scan
        std::vector<int> sensor_addresses;  // Addresses of all rangefinder sensors
        std::vector<std::string> sensor_names;  // Names of rangefinder sensors
        std::vector<int> site_ids;     // Site IDs for ray origins
        int scan_site_id{-1};          // Site ID of lidar_scan_site (Z-up, for ray direction)
        double angle_min;              // Minimum angle (radians)
        double angle_max;              // Maximum angle (radians)
        double range_min;              // Minimum range (meters)
        double range_max;              // Maximum range (meters)

        bool isValid() const {
            return !sensor_addresses.empty() && !frame_id.empty();
        }
    };

    class LidarSensor {
    public:
        LidarSensor(rclcpp::Node::SharedPtr &node, mjModel_ *model, mjData_ *data,
                    const LidarSensorStruct &sensor, std::atomic<bool>* stop, double frequency);
    private:
        void update();

        std::atomic<bool>* stop_;

        rclcpp::Node::SharedPtr nh_;

        rclcpp::TimerBase::SharedPtr timer_;

        using LaserScanPublisher = realtime_tools::RealtimePublisher<sensor_msgs::msg::LaserScan>;
        using LaserScanPublisherPtr = std::unique_ptr<LaserScanPublisher>;
        rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
        LaserScanPublisherPtr laserscan_publisher_;

        mjModel* mujoco_model_ = nullptr;
        mjData* mujoco_data_ = nullptr;

        LidarSensorStruct sensor_;
        int robot_body_id_ = -1;  // Body ID of robot base to exclude from raycast
    };
}
#endif //MUJOCO_ROS2_CONTROL_LIDAR_SENSOR_HPP
