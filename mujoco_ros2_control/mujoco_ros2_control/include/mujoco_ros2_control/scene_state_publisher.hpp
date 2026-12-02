/*
 * Copyright 2026 ETRI (Electronics and Telecommunications Research Institute)
 *
 * Licensed under the BSD-3-Clause license (same terms as the enclosing
 * mujoco_ros2_control package, Copyright (c) 2023, DFKI GmbH).
 *
 * Written by SHO.LEE on 2026-11-04: 신규 파일 — 모든 body의 world 자세/속도(xpos, xquat, 원점 속도)를
 *     이름 배열과 함께 발행하는 렌더러 동기화용 퍼블리셔. 관절각(qpos)이 아니라 body 자세를 보내므로
 *     렌더러가 FK를 재현할 필요가 없고, 로봇 형태에 무관하다.
 */

#ifndef MUJOCO_ROS2_CONTROL_SCENE_STATE_PUBLISHER_HPP
#define MUJOCO_ROS2_CONTROL_SCENE_STATE_PUBLISHER_HPP

#include <cstdint>
#include <memory>

#include <mujoco/mujoco.h>
#include <mujoco_sim_msgs/msg/scene_schema.hpp>
#include <mujoco_sim_msgs/msg/scene_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace mujoco_ros2_control {

/**
 * @class SceneStatePublisher
 * @brief MuJoCo 씬의 body world 자세/속도를 렌더러(언리얼 등)가 그대로 그릴 수 있는 형태로 발행한다.
 *
 * 토픽:
 *   /mujoco/scene_schema  mujoco_sim_msgs/msg/SceneSchema  (reliable, transient_local, 1회)
 *       body 이름/부모/가동 여부. SceneState 배열의 인덱스 = MuJoCo body id = 이 배열 인덱스.
 *   /mujoco/scene_state   mujoco_sim_msgs/msg/SceneState   (SensorDataQoS = best_effort)
 *       모든 body의 xpos/xquat와 원점 world 속도, 시뮬 시각, 프레임 번호.
 *
 * 발행 시점: 플러그인의 update() 루프가 mj_step 직후(sim_mutex_ 잠금 안)에 update()를 부른다.
 * 그래서 한 메시지의 body들은 모두 같은 step의 상태이고, 별도 mutex 없이 안전하다.
 * 주기는 **시뮬 시간** 기준이다(frequency Hz). real_time_factor 를 낮춰 빨리 돌리면 벽시계로는
 * 그만큼 자주 나간다 — /clock·카메라와 같은 규약이며, 렌더러 쪽 브리지가 벽시계로 간추리면 된다.
 * 직렬화/전송은 realtime_tools::RealtimePublisher 의 별도 스레드가 하므로 mj_step 을 막지 않는다.
 * 그 스레드가 아직 이전 메시지를 보내는 중이면(trylock 실패) 그 주기는 건너뛴다.
 */
class SceneStatePublisher {
public:
    /**
     * @param node       퍼블리셔를 만들 노드
     * @param model      MuJoCo 모델
     * @param data       MuJoCo 데이터 (메인 스레드가 step 한다)
     * @param frequency  발행 주기(Hz, 시뮬 시간 기준). 0 이하이면 매 step 발행한다.
     */
    SceneStatePublisher(rclcpp::Node::SharedPtr node, const mjModel* model, const mjData* data,
                        double frequency);

    /// mj_step 직후 메인 스레드에서 부른다. 주기가 됐을 때만 실제로 발행한다.
    void update();

    /// 씬 스키마(이름 배열)를 다시 발행한다. 생성자가 한 번 부르고, transient_local 이라 보통 재호출은 불필요.
    void publishSchema();

private:
    using StatePublisher = realtime_tools::RealtimePublisher<mujoco_sim_msgs::msg::SceneState>;

    rclcpp::Node::SharedPtr node_;
    const mjModel* model_;
    const mjData* data_;
    double period_;            ///< 발행 간격(시뮬 초). 0 이면 매 step
    double next_pub_time_;     ///< 다음 발행 예정 시뮬 시각 (period_ 씩 누적, 첫 호출 전 -1)
    uint64_t frame_;           ///< 발행 순번

    rclcpp::Publisher<mujoco_sim_msgs::msg::SceneSchema>::SharedPtr schema_pub_;
    rclcpp::Publisher<mujoco_sim_msgs::msg::SceneState>::SharedPtr state_pub_;
    std::unique_ptr<StatePublisher> rt_state_pub_;
};

}  // namespace mujoco_ros2_control

#endif  // MUJOCO_ROS2_CONTROL_SCENE_STATE_PUBLISHER_HPP
