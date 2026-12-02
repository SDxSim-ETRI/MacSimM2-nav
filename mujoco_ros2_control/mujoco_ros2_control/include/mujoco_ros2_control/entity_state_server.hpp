/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license (same terms as the enclosing
 * mujoco_ros2_control package, Copyright (c) 2023, DFKI GmbH).
 *
 * Written by SHO.LEE on 2026-08-26: 신규 파일 — MuJoCo body 자세를 읽고(모든 body) 쓰는(free joint body)
 *     ROS 2 서비스. 정책 학습 데이터 수집/평가에서 시뮬 재시작 없이 물체·로봇을 재배치하기 위한 것.
 *     인터페이스는 mujoco_sim_msgs(SetBodyState / GetBodyState / BodyState)다.
 */

#ifndef MUJOCO_ROS2_CONTROL_ENTITY_STATE_SERVER_HPP
#define MUJOCO_ROS2_CONTROL_ENTITY_STATE_SERVER_HPP

#include <mutex>
#include <string>
#include <vector>

#include <mujoco_sim_msgs/srv/get_body_state.hpp>
#include <mujoco_sim_msgs/srv/set_body_state.hpp>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

namespace mujoco_ros2_control {

/**
 * @class EntityStateServer
 * @brief MuJoCo body 자세 조회/설정 서비스.
 *
 * 서비스 (노드 네임스페이스 기준):
 *   ~/set_body_state  mujoco_sim_msgs/srv/SetBodyState
 *       state.name = body 이름. 그 body의 **첫 조인트가 free joint**일 때만 성공한다
 *       (사과 같은 자유 물체, free joint를 가진 로봇 베이스). qpos에 위치/자세를 쓰고
 *       그 조인트의 qvel에 twist(기본 0)를 쓴 뒤 mj_forward를 부른다. 좌표는 world.
 *   ~/get_body_state  mujoco_sim_msgs/srv/GetBodyState
 *       name = body 이름. 어느 body든 xpos/xquat(world)를 돌려준다 (로봇 링크 포함 —
 *       그리퍼 끝단 위치나 사과 높이를 ground truth로 읽는 데 쓴다).
 *
 * 스레드 안전: 서비스 콜백은 executor 스레드에서 돌고 mj_step은 메인 스레드에서 돈다.
 * 호출자가 넘긴 mutex를 두 쪽이 공유한다 — 플러그인의 update()가 mj_step 한 번마다 잠근다.
 */
class EntityStateServer {
public:
    EntityStateServer(rclcpp::Node::SharedPtr node, mjModel* model, mjData* data, std::mutex& sim_mutex);

    /// free joint를 가진 body 이름 목록 (진단 로그용).
    std::vector<std::string> freeBodies() const;

private:
    void handleSet(const std::shared_ptr<mujoco_sim_msgs::srv::SetBodyState::Request> req,
                   std::shared_ptr<mujoco_sim_msgs::srv::SetBodyState::Response> res);
    void handleGet(const std::shared_ptr<mujoco_sim_msgs::srv::GetBodyState::Request> req,
                   std::shared_ptr<mujoco_sim_msgs::srv::GetBodyState::Response> res);

    /// body의 첫 조인트가 free joint면 그 qpos 주소를, 아니면 -1을 돌려준다.
    int freeJointQposAddr(int body_id, int* dof_addr) const;

    rclcpp::Node::SharedPtr node_;
    mjModel* model_;
    mjData* data_;
    std::mutex& sim_mutex_;
    rclcpp::Service<mujoco_sim_msgs::srv::SetBodyState>::SharedPtr set_srv_;
    rclcpp::Service<mujoco_sim_msgs::srv::GetBodyState>::SharedPtr get_srv_;
};

}  // namespace mujoco_ros2_control

#endif  // MUJOCO_ROS2_CONTROL_ENTITY_STATE_SERVER_HPP
