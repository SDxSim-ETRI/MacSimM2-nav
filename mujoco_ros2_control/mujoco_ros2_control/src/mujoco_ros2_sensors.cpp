/**
 * @file mujoco_ros2_sensors.cpp
 * @brief This file contains the implementation of Sensor handler.
 *
 * @author Adrian Danzglock
 * @date 2023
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
 * Modified by SHO.LEE on 2026-03-23: MJCF의 rangefinder 센서를 탐지해 LiDAR 센서로 등록하는 로직 추가
 */

#include <utility>
#include "mujoco_ros2_sensors/mujoco_ros2_sensors.hpp"

namespace mujoco_ros2_sensors {
    MujocoRos2Sensors::MujocoRos2Sensors(rclcpp::executors::MultiThreadedExecutor::SharedPtr executor, mjModel_ *model,
                                         mjData_ *data, std::map<std::string, Sensors> sensors) {
        this->executor_ = executor;
        this->mujoco_model_ = model;
        this->mujoco_data_ = data;
        this->sensors_ = std::move(sensors);

        std::vector<PoseSensorStruct> pose_sensors;
        std::vector<WrenchSensorStruct> wrench_sensors;
        std::vector<ImuSensorStruct> imu_sensors;
        std::map<std::string, LidarSensorStruct> lidar_sensors_map;  // Group rangefinders by prefix
        
        for (const auto &sensor : sensors_) {
            PoseSensorStruct pose_sensor;
            WrenchSensorStruct wrench_sensor;
            ImuSensorStruct imu_sensor;
            for (int i = 0; i < sensor.second.sensor_ids.size(); i++) {
                auto &sensor_id = sensor.second.sensor_ids[i];
                auto &sensor_type = sensor.second.sensor_types[i];
                auto &sensor_name = sensor.second.sensor_names[i];
                auto &sensor_address = sensor.second.sensor_addresses[i];
                auto &dimension = sensor.second.sensor_dimensions[i];
                if (sensor_type == mjSENS_FRAMEPOS) {
                    if (pose_sensor.position) {
                        RCLCPP_WARN(rclcpp::get_logger("pose_sensor_registration"), "Position sensor with address %d already registered, ignoring second sensor with address %d", pose_sensor.position_sensor_adr, sensor_address);
                        continue;
                    }
                    pose_sensor.body_name = sensor.first;
                    pose_sensor.position_sensor_adr = sensor_address;
                    pose_sensor.position = true;
                } else if (sensor_type == mjSENS_FRAMEQUAT) {
                    if (pose_sensor.orientation) {
                        RCLCPP_WARN(rclcpp::get_logger("pose_sensor_registration"), "Orientation sensor with address %d already registered, ignoring second sensor with address %d", pose_sensor.orientation_sensor_adr, sensor_address);
                        continue;
                    }
                    pose_sensor.body_name = sensor.first;
                    pose_sensor.orientation_sensor_adr = sensor_address;
                    pose_sensor.orientation = true;
                } else if (sensor.second.sensor_types[i] == mjSENS_FORCE) {
                    if (wrench_sensor.force) {
                        RCLCPP_WARN(rclcpp::get_logger("wrench_sensor_registration"), "Force sensor with address %d already registered, ignoring second sensor with address %d", wrench_sensor.force_sensor_adr, sensor_address);
                        continue;
                    }
                    wrench_sensor.body_name = sensor.first;
                    wrench_sensor.force_sensor_adr = sensor_address;
                    wrench_sensor.force = true;
                } else if (sensor.second.sensor_types[i] == mjSENS_TORQUE) {
                    if (wrench_sensor.torque) {
                        RCLCPP_WARN(rclcpp::get_logger("wrench_sensor_registration"), "Torque sensor with address %d already registered, ignoring second sensor with address %d", wrench_sensor.torque_sensor_adr, sensor_address);
                        continue;
                    }
                    wrench_sensor.body_name = sensor.first;
                    wrench_sensor.torque_sensor_adr = sensor_address;
                    wrench_sensor.torque = true;
                } else  if (sensor.second.sensor_types[i] == mjSENS_ACCELEROMETER) {
                    if (imu_sensor.accel) {
                        RCLCPP_WARN(rclcpp::get_logger("imu_sensor_registration"), "Accel sensor with address %d already registered, ignoring second sensor with address %d", imu_sensor.accel_sensor_adr, sensor_address);
                        continue;
                    }
                    imu_sensor.body_name = sensor.first;
                    imu_sensor.accel_sensor_adr = sensor_address;
                    imu_sensor.accel = true;
                } else if (sensor.second.sensor_types[i] == mjSENS_GYRO) {
                    if (imu_sensor.gyro) {
                        RCLCPP_WARN(rclcpp::get_logger("imu_sensor_registration"), "Gyro sensor with address %d already registered, ignoring second sensor with address %d", imu_sensor.gyro_sensor_adr, sensor_address);
                        continue;
                    }
                    imu_sensor.body_name = sensor.first;
                    imu_sensor.gyro_sensor_adr = sensor_address;
                    imu_sensor.gyro = true;
                } else if (sensor_type == mjSENS_RANGEFINDER) {
                    // Group rangefinder sensors by prefix (e.g., "lidar_ray_0" -> "lidar")
                    std::string sensor_name_str = sensor_name;
                    std::string prefix = "lidar";  // Default prefix
                    
                    // Extract prefix from sensor name (e.g., "lidar_ray_0" -> "lidar")
                    size_t pos = sensor_name_str.find("_ray_");
                    if (pos != std::string::npos) {
                        prefix = sensor_name_str.substr(0, pos);
                    }
                    
                    // Initialize or update the lidar sensor struct for this prefix
                    if (lidar_sensors_map.find(prefix) == lidar_sensors_map.end()) {
                        LidarSensorStruct lidar_sensor;
                        lidar_sensor.sensor_name = prefix;
                        lidar_sensor.frame_id = "scan_frame";  // Z-up frame for SLAM/Nav2
                        lidar_sensor.angle_min = -2.35619;  // -135 degrees
                        lidar_sensor.angle_max = 2.35619;   // +135 degrees
                        lidar_sensor.range_min = 0.05;      // meters (SICK TIM 5xx working range min)
                        lidar_sensor.range_max = 25.0;      // meters (from MJCF cutoff)
                        // Look up lidar_scan_site (Z-up, sibling of laser_frame)
                        lidar_sensor.scan_site_id = mj_name2id(model, mjOBJ_SITE, "lidar_scan_site");
                        lidar_sensors_map[prefix] = lidar_sensor;
                    }
                    
                    lidar_sensors_map[prefix].sensor_addresses.push_back(sensor_address);
                    lidar_sensors_map[prefix].sensor_names.push_back(sensor_name);
                }
                if ((sensor_type == mjSENS_FRAMEPOS || sensor_type == mjSENS_FRAMEQUAT) && pose_sensor.frame_id.empty()) {
                    pose_sensor.frame_id = get_frame_id(sensor_id);
                } else if ((sensor_type == mjSENS_FORCE || sensor_type == mjSENS_TORQUE) && wrench_sensor.frame_id.empty()) {
                    wrench_sensor.frame_id = get_frame_id(sensor_id);
                } else if ((sensor_type == mjSENS_ACCELEROMETER || sensor_type == mjSENS_GYRO) && imu_sensor.frame_id.empty()) {
                    imu_sensor.frame_id = get_frame_id(sensor_id);
                }
            }
            if (!pose_sensor.frame_id.empty()) {
                pose_sensors.push_back(pose_sensor);
            }
            if (!wrench_sensor.frame_id.empty()) {
                wrench_sensors.push_back(wrench_sensor);
            }
            if (!imu_sensor.frame_id.empty()) {
                imu_sensors.push_back(imu_sensor);
            }
        }

        // Convert lidar sensors map to vector
        std::vector<LidarSensorStruct> lidar_sensors;
        for (const auto &lidar_pair : lidar_sensors_map) {
            lidar_sensors.push_back(lidar_pair.second);
        }

        register_pose_sensors(pose_sensors);
        register_wrench_sensors(wrench_sensors);
        register_imu_sensors(imu_sensors);
        register_lidar_sensors(lidar_sensors);
    }

    MujocoRos2Sensors::~MujocoRos2Sensors() {
        for (auto &node : pose_sensor_nodes_) {
            node.reset();
        }
        for (auto &obj : pose_sensor_objs_) {
            obj.reset();
        }
        for (auto &node : wrench_sensor_nodes_) {
            node.reset();
        }
        for (auto &obj : wrench_sensor_objs_) {
            obj.reset();
        }
        for (auto &node : imu_sensor_nodes_) {
            node.reset();
        }
        for (auto &obj : imu_sensor_objs_) {
            obj.reset();
        }
        for (auto &node : lidar_sensor_nodes_) {
            node.reset();
        }
        for (auto &obj : lidar_sensor_objs_) {
            obj.reset();
        }
    }

    std::string MujocoRos2Sensors::get_frame_id(int sensor_id) {
        if (mujoco_model_->sensor_refid[sensor_id] == -1) {
            const auto &obj_type = mujoco_model_->sensor_objtype[sensor_id];
            const auto &obj_id = mujoco_model_->sensor_objid[sensor_id];
            return mj_id2name(mujoco_model_, obj_type, obj_id);
        } else {
            const auto &frame_id = mujoco_model_->sensor_refid[sensor_id];
            const auto &frame_type = mujoco_model_->sensor_reftype[sensor_id];
            return mj_id2name(mujoco_model_, frame_type, frame_id);
        }
    }

    void MujocoRos2Sensors::register_pose_sensors(const std::vector<PoseSensorStruct> &sensors) {
        pose_sensor_objs_.resize(sensors.size());

        for (size_t i = 0; i < sensors.size(); i++) {
            const auto &sensor = sensors[i];
            if (!sensor.isValid()) {
                std::string value;
                if (sensor.position) {
                    value = "Position";
                } else if (sensor.orientation) {
                    value = "Orientation";
                } else {
                    value = "Nothing";
                }
                RCLCPP_WARN(rclcpp::get_logger("pose_sensor_registration"), "Pose sensor have only %s", value.c_str());
            }
            std::string name = sensor.body_name;

            auto node = pose_sensor_nodes_.emplace_back(rclcpp::Node::make_shared(name + "_pose_sensor", rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}})));
            executor_->add_node(node);
            pose_sensor_objs_.at(i).reset(new PoseSensor(node, mujoco_model_, mujoco_data_, sensor, stop_, 100.0));
            RCLCPP_INFO(rclcpp::get_logger("pose_sensor_registration"), "[%s] frame: %s", sensor.body_name.c_str(), sensor.frame_id.c_str());
        }
    }

    void MujocoRos2Sensors::register_wrench_sensors(const std::vector<WrenchSensorStruct> &sensors) {
        wrench_sensor_objs_.resize(sensors.size());

        for (size_t i = 0; i < sensors.size(); i++) {
            const auto &sensor = sensors[i];
            if (!sensor.isValid()) {
                std::string value;
                if (sensor.force) {
                    value = "Force";
                } else if (sensor.torque) {
                    value = "Torque";
                } else {
                    value = "Nothing";
                }
                RCLCPP_WARN(rclcpp::get_logger("wrench_sensor_registration"), "Wrench sensor have only %s", value.c_str());
            }
            std::string name = sensor.body_name;

            auto node = wrench_sensor_nodes_.emplace_back(rclcpp::Node::make_shared(name + "_wrench_sensor", rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}})));
            executor_->add_node(node);
            wrench_sensor_objs_.at(i).reset(new WrenchSensor(node, mujoco_model_, mujoco_data_, sensor, stop_, 100.0));
            RCLCPP_INFO(rclcpp::get_logger("wrench_sensor_registration"), "[%s] frame: %s", sensor.body_name.c_str(), sensor.frame_id.c_str());
        }
    }

    void MujocoRos2Sensors::register_imu_sensors(const std::vector<ImuSensorStruct> &sensors) {
        imu_sensor_objs_.resize(sensors.size());

        for (size_t i = 0; i < sensors.size(); i++) {
            const auto &sensor = sensors[i];
            if (!sensor.isValid()) {
                std::string value;
                if (sensor.gyro) {
                    value = "Gyro";
                } else if (sensor.accel) {
                    value = "Accel";
                } else {
                    value = "Nothing";
                }
                RCLCPP_WARN(rclcpp::get_logger("imu_sensor_registration"), "IMU sensor have only %s", value.c_str());
            }
            std::string name = sensor.body_name;

            auto node = imu_sensor_nodes_.emplace_back(rclcpp::Node::make_shared(name + "_imu_sensor", rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}})));
            executor_->add_node(node);
            imu_sensor_objs_.at(i).reset(new ImuSensor(node, mujoco_model_, mujoco_data_, sensor, stop_, 1000.0));
            RCLCPP_INFO(rclcpp::get_logger("imu_sensor_registration"), "[%s] frame: %s", sensor.body_name.c_str(), sensor.frame_id.c_str());
        }
    }

    void MujocoRos2Sensors::register_lidar_sensors(const std::vector<LidarSensorStruct> &sensors) {
        lidar_sensor_objs_.resize(sensors.size());

        for (size_t i = 0; i < sensors.size(); i++) {
            const auto &sensor = sensors[i];
            if (!sensor.isValid()) {
                RCLCPP_WARN(rclcpp::get_logger("lidar_sensor_registration"), "LIDAR sensor %s is invalid", sensor.sensor_name.c_str());
                continue;
            }
            std::string name = sensor.sensor_name;

            auto node = lidar_sensor_nodes_.emplace_back(rclcpp::Node::make_shared(name + "_lidar_sensor", rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", true}})));
            executor_->add_node(node);
            // [변경 2026-03-23] 10.0 Hz → 25.0 Hz
            // 기존 10 Hz에서는 빠른 회전 시 100 ms 동안 로봇이 수십 도 이동하여
            // SLAM Toolbox의 스캔 매칭이 실패하고 맵이 겹쳐지는 현상 발생.
            // SLAM Toolbox 권장 최소 주파수는 20~25 Hz 이상.
            lidar_sensor_objs_.at(i).reset(new LidarSensor(node, mujoco_model_, mujoco_data_, sensor, stop_, 25.0));
            RCLCPP_INFO(rclcpp::get_logger("lidar_sensor_registration"), "[%s] frame: %s, rays: %zu, range: [%.2f, %.2f]m", 
                        sensor.sensor_name.c_str(), sensor.frame_id.c_str(), 
                        sensor.sensor_addresses.size(), sensor.range_min, sensor.range_max);
        }
    }
}