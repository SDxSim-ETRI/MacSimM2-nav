/**
 * @file lidar_sensor.cpp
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
 * Modified by SHO.LEE on 2026-03-23: 신규 파일 — mj_ray() 레이캐스트로 LaserScan(/scan)을 발행하는 LiDAR 센서
 *     구현
 */
#include "mujoco_ros2_sensors/lidar_sensor.hpp"

namespace mujoco_ros2_sensors {

    LidarSensor::LidarSensor(rclcpp::Node::SharedPtr &node, mjModel_ *model, mjData_ *data,
                             const LidarSensorStruct &sensor, std::atomic<bool>* stop, double frequency) {
        this->nh_ = node;
        this->mujoco_model_ = model;
        this->mujoco_data_ = data;
        this->sensor_ = sensor;

        // Find the robot base_link body ID to exclude from raycast
        int base_link_id = mj_name2id(model, mjOBJ_BODY, "base_link");
        if (base_link_id >= 0) {
            this->robot_body_id_ = base_link_id;
            RCLCPP_INFO(nh_->get_logger(), "Found base_link body ID: %d for raycast exclusion", base_link_id);
        } else {
            RCLCPP_WARN(nh_->get_logger(), "Could not find base_link body, raycast may hit robot itself");
            this->robot_body_id_ = -1;
        }

        // Pre-compute site IDs from sensor names
        sensor_.site_ids.resize(sensor_.sensor_names.size());
        for (size_t i = 0; i < sensor_.sensor_names.size(); i++) {
            // Extract site name from sensor name (e.g., "lidar_ray_0" -> "ray_0")
            std::string sensor_name = sensor_.sensor_names[i];
            std::string site_name = sensor_name;
            
            // Try to find site with the same name as sensor
            int site_id = mj_name2id(model, mjOBJ_SITE, sensor_name.c_str());
            
            // If not found, try removing prefix (e.g., "lidar_" prefix)
            if (site_id < 0) {
                size_t underscore_pos = sensor_name.find('_');
                if (underscore_pos != std::string::npos) {
                    site_name = sensor_name.substr(underscore_pos + 1);
                    site_id = mj_name2id(model, mjOBJ_SITE, site_name.c_str());
                }
            }
            
            sensor_.site_ids[i] = site_id;
            
            if (site_id < 0) {
                RCLCPP_WARN(nh_->get_logger(), 
                    "Could not find site for sensor '%s', will use rangefinder data", 
                    sensor_name.c_str());
            }
        }

        // Publish to /scan topic (absolute path for Nav2 compatibility)
        // Use SystemDefaultsQoS for better compatibility with Nav2 subscribers
        this->publisher_ = nh_->create_publisher<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SystemDefaultsQoS());
        this->laserscan_publisher_ = std::make_unique<LaserScanPublisher>(publisher_);
        
        laserscan_publisher_->lock();
        laserscan_publisher_->msg_.header.frame_id = sensor_.frame_id;
        laserscan_publisher_->msg_.angle_min = sensor_.angle_min;
        laserscan_publisher_->msg_.angle_max = sensor_.angle_max;
        
        // Calculate angle increment based on number of rays
        int num_rays = sensor_.sensor_addresses.size();
        if (num_rays > 1) {
            laserscan_publisher_->msg_.angle_increment = 
                (sensor_.angle_max - sensor_.angle_min) / (num_rays - 1);
        } else {
            laserscan_publisher_->msg_.angle_increment = 0.0;
        }
        
        laserscan_publisher_->msg_.time_increment = 0.0;
        laserscan_publisher_->msg_.scan_time = 1.0 / frequency;
        laserscan_publisher_->msg_.range_min = sensor_.range_min;
        laserscan_publisher_->msg_.range_max = sensor_.range_max;
        
        // Preallocate ranges vector
        laserscan_publisher_->msg_.ranges.resize(num_rays);
        laserscan_publisher_->msg_.intensities.resize(0);  // Not using intensities
        
        laserscan_publisher_->unlock();

        timer_ = nh_->create_wall_timer(
                std::chrono::duration<double>(1.0 / frequency),
                std::bind(&LidarSensor::update, this));
    }

    void LidarSensor::update() {
        if (laserscan_publisher_->trylock()) {
            laserscan_publisher_->msg_.header.stamp = nh_->now();
            
            int num_rays = sensor_.sensor_addresses.size();
            double angle_increment = (num_rays > 1) ?
                (sensor_.angle_max - sensor_.angle_min) / (num_rays - 1) : 0.0;

            if (sensor_.scan_site_id >= 0) {
                // Use scan_frame (Z-up) site for position and orientation
                // Ray directions computed analytically from scan angle + scan_frame rotation
                mjtNum* scan_pos = mujoco_data_->site_xpos + 3 * sensor_.scan_site_id;
                mjtNum* scan_mat = mujoco_data_->site_xmat + 9 * sensor_.scan_site_id;

                for (size_t i = 0; i < (size_t)num_rays; i++) {
                    double angle = sensor_.angle_min + i * angle_increment;
                    mjtNum ray_dir[3] = {
                        scan_mat[0] * std::cos(angle) + scan_mat[1] * std::sin(angle),
                        scan_mat[3] * std::cos(angle) + scan_mat[4] * std::sin(angle),
                        scan_mat[6] * std::cos(angle) + scan_mat[7] * std::sin(angle)
                    };

                    int geom_id = -1;
                    const mjtByte geomgroup[mjNGROUP] = {1, 1, 0, 1, 0, 0};
                    mjtNum distance = mj_ray(
                        mujoco_model_, mujoco_data_,
                        scan_pos, ray_dir, geomgroup, 1, -1, &geom_id);

                    if (distance < 0.0 || distance > sensor_.range_max) {
                        laserscan_publisher_->msg_.ranges[i] = sensor_.range_max;
                    } else if (distance < sensor_.range_min) {
                        laserscan_publisher_->msg_.ranges[i] = sensor_.range_min;
                    } else {
                        laserscan_publisher_->msg_.ranges[i] = static_cast<float>(distance);
                    }
                }
            } else {
                // Fallback: use individual ray sites (per-site rotation)
                for (size_t i = 0; i < (size_t)num_rays; i++) {
                    int sensor_adr = sensor_.sensor_addresses[i];
                    int site_id = (i < sensor_.site_ids.size()) ? sensor_.site_ids[i] : -1;

                    if (site_id < 0) {
                        mjtNum range_value = mujoco_data_->sensordata[sensor_adr];
                        if (range_value < 0.0 || range_value > sensor_.range_max) {
                            laserscan_publisher_->msg_.ranges[i] = sensor_.range_max;
                        } else if (range_value < sensor_.range_min) {
                            laserscan_publisher_->msg_.ranges[i] = sensor_.range_min;
                        } else {
                            laserscan_publisher_->msg_.ranges[i] = static_cast<float>(range_value);
                        }
                        continue;
                    }

                    mjtNum* site_pos = mujoco_data_->site_xpos + 3 * site_id;
                    mjtNum* site_mat = mujoco_data_->site_xmat + 9 * site_id;
                    mjtNum ray_dir[3] = {site_mat[0], site_mat[3], site_mat[6]};

                    int geom_id = -1;
                    const mjtByte geomgroup[mjNGROUP] = {1, 1, 0, 1, 0, 0};
                    mjtNum distance = mj_ray(
                        mujoco_model_, mujoco_data_,
                        site_pos, ray_dir, geomgroup, 1, -1, &geom_id);

                    if (distance < 0.0 || distance > sensor_.range_max) {
                        laserscan_publisher_->msg_.ranges[i] = sensor_.range_max;
                    } else if (distance < sensor_.range_min) {
                        laserscan_publisher_->msg_.ranges[i] = sensor_.range_min;
                    } else {
                        laserscan_publisher_->msg_.ranges[i] = static_cast<float>(distance);
                    }
                }
            }

            laserscan_publisher_->unlockAndPublish();
        }
    }
}
