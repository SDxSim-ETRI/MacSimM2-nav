/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license (same terms as the enclosing
 * mujoco_ros2_control package, Copyright (c) 2023, DFKI GmbH).
 *
 * Written by SHO.LEE on 2026-08-26: 신규 파일 — MuJoCo body 자세 조회/설정 서비스 구현 (헤더 참고)
 */

#include "mujoco_ros2_control/entity_state_server.hpp"

#include <sstream>

namespace mujoco_ros2_control {

EntityStateServer::EntityStateServer(rclcpp::Node::SharedPtr node, mjModel* model, mjData* data,
                                     std::mutex& sim_mutex)
    : node_(std::move(node)), model_(model), data_(data), sim_mutex_(sim_mutex) {
    using namespace std::placeholders;
    set_srv_ = node_->create_service<mujoco_sim_msgs::srv::SetBodyState>(
        "~/set_body_state", std::bind(&EntityStateServer::handleSet, this, _1, _2));
    get_srv_ = node_->create_service<mujoco_sim_msgs::srv::GetBodyState>(
        "~/get_body_state", std::bind(&EntityStateServer::handleGet, this, _1, _2));

    std::ostringstream names;
    for (const auto& n : freeBodies()) names << n << ' ';
    RCLCPP_INFO(node_->get_logger(),
                "EntityStateServer: ~/set_body_state, ~/get_body_state (free bodies: %s)",
                names.str().c_str());
}

std::vector<std::string> EntityStateServer::freeBodies() const {
    std::vector<std::string> out;
    for (int b = 1; b < model_->nbody; ++b) {
        int dof;
        if (freeJointQposAddr(b, &dof) >= 0) {
            const char* n = mj_id2name(model_, mjOBJ_BODY, b);
            out.emplace_back(n ? n : ("body" + std::to_string(b)));
        }
    }
    return out;
}

int EntityStateServer::freeJointQposAddr(int body_id, int* dof_addr) const {
    if (model_->body_jntnum[body_id] < 1) return -1;
    const int jnt = model_->body_jntadr[body_id];
    if (model_->jnt_type[jnt] != mjJNT_FREE) return -1;
    if (dof_addr) *dof_addr = model_->jnt_dofadr[jnt];
    return model_->jnt_qposadr[jnt];
}

void EntityStateServer::handleSet(const std::shared_ptr<mujoco_sim_msgs::srv::SetBodyState::Request> req,
                                  std::shared_ptr<mujoco_sim_msgs::srv::SetBodyState::Response> res) {
    const int body = mj_name2id(model_, mjOBJ_BODY, req->state.name.c_str());
    if (body < 0) {
        RCLCPP_WARN(node_->get_logger(), "set_body_state: body '%s' 없음", req->state.name.c_str());
        res->success = false;
        res->message = "body not found: " + req->state.name;
        return;
    }
    int dof = -1;
    const int qadr = freeJointQposAddr(body, &dof);
    if (qadr < 0) {
        RCLCPP_WARN(node_->get_logger(),
                    "set_body_state: body '%s'는 free joint가 아니라 자세를 쓸 수 없음 (읽기만 가능)",
                    req->state.name.c_str());
        res->success = false;
        res->message = "body has no free joint (read-only): " + req->state.name;
        return;
    }
    const auto& p = req->state.pose.position;
    const auto& q = req->state.pose.orientation;
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    // 영 쿼터니언은 "자세 유지"로 해석한다 (geometry_msgs 기본값이 0,0,0,1이라 보통 오지 않음).
    const bool keep_orientation = norm < 1e-9;
    {
        std::lock_guard<std::mutex> lock(sim_mutex_);
        data_->qpos[qadr + 0] = p.x;
        data_->qpos[qadr + 1] = p.y;
        data_->qpos[qadr + 2] = p.z;
        if (!keep_orientation) {
            // MuJoCo 쿼터니언은 (w, x, y, z), ROS는 (x, y, z, w).
            data_->qpos[qadr + 3] = q.w / norm;
            data_->qpos[qadr + 4] = q.x / norm;
            data_->qpos[qadr + 5] = q.y / norm;
            data_->qpos[qadr + 6] = q.z / norm;
        }
        for (int i = 0; i < 6; ++i) data_->qvel[dof + i] = 0.0;
        // twist가 오면 초기 속도로 쓴다 (선속도 3 + 각속도 3).
        const auto& tw = req->state.twist;
        data_->qvel[dof + 0] = tw.linear.x;
        data_->qvel[dof + 1] = tw.linear.y;
        data_->qvel[dof + 2] = tw.linear.z;
        data_->qvel[dof + 3] = tw.angular.x;
        data_->qvel[dof + 4] = tw.angular.y;
        data_->qvel[dof + 5] = tw.angular.z;
        mj_forward(model_, data_);
    }
    RCLCPP_INFO(node_->get_logger(), "set_body_state: '%s' -> (%.3f, %.3f, %.3f)",
                req->state.name.c_str(), p.x, p.y, p.z);
    res->success = true;
}

void EntityStateServer::handleGet(const std::shared_ptr<mujoco_sim_msgs::srv::GetBodyState::Request> req,
                                  std::shared_ptr<mujoco_sim_msgs::srv::GetBodyState::Response> res) {
    const int body = mj_name2id(model_, mjOBJ_BODY, req->name.c_str());
    if (body < 0) {
        res->success = false;
        res->message = "body not found: " + req->name;
        return;
    }
    res->state.name = req->name;
    {
        std::lock_guard<std::mutex> lock(sim_mutex_);
        const mjtNum* xpos = data_->xpos + 3 * body;
        const mjtNum* xquat = data_->xquat + 4 * body;  // (w, x, y, z)
        res->state.pose.position.x = xpos[0];
        res->state.pose.position.y = xpos[1];
        res->state.pose.position.z = xpos[2];
        res->state.pose.orientation.w = xquat[0];
        res->state.pose.orientation.x = xquat[1];
        res->state.pose.orientation.y = xquat[2];
        res->state.pose.orientation.z = xquat[3];
        // cvel: body 프레임 원점의 6D 속도 (각속도 3, 선속도 3 순서).
        const mjtNum* cvel = data_->cvel + 6 * body;
        res->state.twist.angular.x = cvel[0];
        res->state.twist.angular.y = cvel[1];
        res->state.twist.angular.z = cvel[2];
        res->state.twist.linear.x = cvel[3];
        res->state.twist.linear.y = cvel[4];
        res->state.twist.linear.z = cvel[5];
        res->header.stamp = rclcpp::Time(static_cast<int64_t>(data_->time * 1e9), RCL_ROS_TIME);
    }
    res->header.frame_id = "world";
    res->success = true;
}

}  // namespace mujoco_ros2_control
