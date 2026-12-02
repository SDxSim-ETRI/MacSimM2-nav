/**
 * @file pose_sensor.cpp
 * @brief This file contains the implementation of pose sensor.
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
 * Modified by SHO.LEE on 2026-07-20: IMU 메시지 covariance 초기화 추가 (orientation 미제공 표시 및 각속도/선가속도
 *     대각 공분산 명시)
 */
#include "mujoco_ros2_sensors/imu_sensor.hpp"
namespace mujoco_ros2_sensors {

    ImuSensor::ImuSensor(rclcpp::Node::SharedPtr &node, mjModel_ *model, mjData_ *data,
                           const ImuSensorStruct &sensor, std::atomic<bool>* stop, double frequency) {
        this->nh_ = node;
        this->mujoco_data_ = data;
        this->sensor_ = sensor;

        this->publisher_ = nh_->create_publisher<sensor_msgs::msg::Imu>("~/imu", rclcpp::SystemDefaultsQoS());
        this->imu_publisher_ = std::make_unique<ImuPublisher>(publisher_);
        imu_publisher_->lock();
        imu_publisher_->msg_.header.frame_id = sensor_.frame_id;
        // orientation_covariance[0] = -1: 이 IMU는 방향(quaternion)을 제공하지 않음(gyro/accel 전용).
        // robot_localization 등 소비자가 orientation을 무시하도록 하는 표준 관례.
        imu_publisher_->msg_.orientation_covariance[0] = -1.0;
        // 대각 covariance를 명시한다. 0으로 두면 소비자(EKF)가 측정을 과신하거나
        // 특이행렬을 만들 수 있다. 시뮬레이션 IMU 기준 소량 노이즈 값.
        imu_publisher_->msg_.angular_velocity_covariance[0] = 1e-4;
        imu_publisher_->msg_.angular_velocity_covariance[4] = 1e-4;
        imu_publisher_->msg_.angular_velocity_covariance[8] = 1e-4;
        imu_publisher_->msg_.linear_acceleration_covariance[0] = 1e-2;
        imu_publisher_->msg_.linear_acceleration_covariance[4] = 1e-2;
        imu_publisher_->msg_.linear_acceleration_covariance[8] = 1e-2;
        imu_publisher_->unlock();


        timer_ = nh_->create_wall_timer(
                std::chrono::duration<double>(1.0 / frequency),
                std::bind(&ImuSensor::update, this));
    }

    void ImuSensor::update() {
        if (imu_publisher_->trylock()) {
            imu_publisher_->msg_.header.stamp = nh_->now();
            if (sensor_.gyro) {
                imu_publisher_->msg_.angular_velocity.x = mujoco_data_->sensordata[sensor_.gyro_sensor_adr];
                imu_publisher_->msg_.angular_velocity.y = mujoco_data_->sensordata[sensor_.gyro_sensor_adr + 1];
                imu_publisher_->msg_.angular_velocity.z = mujoco_data_->sensordata[sensor_.gyro_sensor_adr + 2];
            }

            if (sensor_.accel) {
                imu_publisher_->msg_.linear_acceleration.x = mujoco_data_->sensordata[sensor_.accel_sensor_adr];
                imu_publisher_->msg_.linear_acceleration.y = mujoco_data_->sensordata[sensor_.accel_sensor_adr + 1];
                imu_publisher_->msg_.linear_acceleration.z = mujoco_data_->sensordata[sensor_.accel_sensor_adr + 2];
            }

            imu_publisher_->unlockAndPublish();
        }

    }
}