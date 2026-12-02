/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license (same terms as the enclosing
 * mujoco_ros2_control package, Copyright (c) 2023, DFKI GmbH).
 *
 * Written by SHO.LEE on 2026-11-04: 신규 파일 — body world 자세/속도 + 이름 배열 퍼블리셔 구현 (헤더 참고)
 */

#include "mujoco_ros2_control/scene_state_publisher.hpp"

#include <string>

namespace mujoco_ros2_control {

namespace {

std::string bodyName(const mjModel* model, int body_id) {
    const char* n = mj_id2name(model, mjOBJ_BODY, body_id);
    return n ? std::string(n) : ("body" + std::to_string(body_id));
}

}  // namespace

SceneStatePublisher::SceneStatePublisher(rclcpp::Node::SharedPtr node, const mjModel* model,
                                         const mjData* data, double frequency)
    : node_(std::move(node)),
      model_(model),
      data_(data),
      period_(frequency > 0.0 ? 1.0 / frequency : 0.0),
      next_pub_time_(-1.0),
      frame_(0) {
    // 스키마: 늦게 붙는 구독자(렌더러 재시작 등)도 받을 수 있게 transient_local.
    schema_pub_ = node_->create_publisher<mujoco_sim_msgs::msg::SceneSchema>(
        "/mujoco/scene_schema", rclcpp::QoS(1).reliable().transient_local());
    // 상태: 고주기 스트림이라 센서 규약(best_effort, keep_last 5). 느린 구독자가 시뮬을 막지 않는다.
    // 구독측은 SensorDataQoS(또는 best_effort)로 붙어야 한다 — reliable 구독자는 매칭되지 않는다.
    state_pub_ = node_->create_publisher<mujoco_sim_msgs::msg::SceneState>(
        "/mujoco/scene_state", rclcpp::SensorDataQoS());
    rt_state_pub_ = std::make_unique<StatePublisher>(state_pub_);

    // 메시지 버퍼를 nbody 크기로 미리 잡아 두어 update()에서 할당이 없게 한다.
    rt_state_pub_->lock();
    rt_state_pub_->msg_.header.frame_id = "world";
    rt_state_pub_->msg_.poses.resize(model_->nbody);
    rt_state_pub_->msg_.twists.resize(model_->nbody);
    rt_state_pub_->unlock();

    publishSchema();

    RCLCPP_INFO(node_->get_logger(),
                "SceneStatePublisher: /mujoco/scene_schema (%d bodies), /mujoco/scene_state at %.1f Hz (sim time)",
                model_->nbody, frequency);
}

void SceneStatePublisher::publishSchema() {
    mujoco_sim_msgs::msg::SceneSchema schema;
    const char* model_name = model_->names;  // 첫 이름은 <mujoco model="..."> 이름
    schema.model_name = model_name ? model_name : "";
    schema.body_names.reserve(model_->nbody);
    schema.parent_ids.reserve(model_->nbody);
    schema.has_dof.reserve(model_->nbody);
    for (int b = 0; b < model_->nbody; ++b) {
        schema.body_names.push_back(bodyName(model_, b));
        schema.parent_ids.push_back(model_->body_parentid[b]);
        // 서브트리 루트(body_rootid)에 dof가 있으면 그 아래 body는 모두 움직일 수 있다.
        // 루트 자신에 dof가 없어도 중간 body에 조인트가 있을 수 있으므로 조상 경로를 따라 올라가며 본다.
        bool movable = false;
        for (int a = b; a > 0; a = model_->body_parentid[a]) {
            if (model_->body_dofnum[a] > 0) { movable = true; break; }
        }
        schema.has_dof.push_back(movable);
    }
    schema_pub_->publish(schema);
}

void SceneStatePublisher::update() {
    const double now = data_->time;
    if (period_ > 0.0 && next_pub_time_ >= 0.0) {
        // 발행 예정 시각 기준으로 판단한다. "마지막 발행 + period" 로 하면 step(2ms)이 period(16.7ms)의
        // 약수가 아닐 때 매번 올림돼 55Hz 로 떨어지므로, 예정 시각을 period 씩 누적해 평균을 맞춘다.
        // 부동소수 오차로 한 step 늦게 잡히지 않도록 반 step 여유를 둔다.
        const double step = model_->opt.timestep;
        if (now + 0.5 * step < next_pub_time_) return;
        // 시뮬 리셋(now < 예정) 이나 긴 정지 뒤에는 밀린 주기를 몰아 보내지 않고 지금부터 다시 센다.
        if (now < next_pub_time_ - period_ || now > next_pub_time_ + period_) next_pub_time_ = now;
    }
    if (!rt_state_pub_->trylock()) return;  // 이전 메시지 전송 중이면 이번 주기는 건너뛴다

    auto& msg = rt_state_pub_->msg_;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(now * 1e9), RCL_ROS_TIME);
    msg.frame = frame_++;
    msg.sim_time = now;

    mjtNum vel[6];
    for (int b = 0; b < model_->nbody; ++b) {
        const mjtNum* xpos = data_->xpos + 3 * b;
        const mjtNum* xquat = data_->xquat + 4 * b;  // (w, x, y, z)
        auto& pose = msg.poses[b];
        pose.position.x = xpos[0];
        pose.position.y = xpos[1];
        pose.position.z = xpos[2];
        pose.orientation.w = xquat[0];
        pose.orientation.x = xquat[1];
        pose.orientation.y = xquat[2];
        pose.orientation.z = xquat[3];

        // body 원점의 6D 속도를 world 프레임으로. cvel은 서브트리 질량중심 기준이라 그대로 쓰면 틀린다.
        mj_objectVelocity(model_, data_, mjOBJ_BODY, b, vel, /*flg_local=*/0);
        auto& twist = msg.twists[b];
        twist.angular.x = vel[0];
        twist.angular.y = vel[1];
        twist.angular.z = vel[2];
        twist.linear.x = vel[3];
        twist.linear.y = vel[4];
        twist.linear.z = vel[5];
    }

    rt_state_pub_->unlockAndPublish();
    next_pub_time_ = (next_pub_time_ < 0.0 ? now : next_pub_time_) + period_;
}

}  // namespace mujoco_ros2_control
