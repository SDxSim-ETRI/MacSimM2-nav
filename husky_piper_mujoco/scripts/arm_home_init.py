#!/usr/bin/env python3
"""arm_home_init.py — spawn 직후 매니퓰레이터를 홈 포지션으로 이동시키는 일회성 노드.

piper_joint_trajectory_controller 가 활성화된 후 launch 파일에서 호출됩니다.
joint_states 수신 + sim_time 동기화를 확인한 뒤 홈 포지션 명령을 보내고 종료합니다.

홈 포지션: joint2=0.5, joint3=-0.4, 나머지=0.0, gripper=open(0.035)
"""

import sys
import time

import rclpy
import rclpy.parameter
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

# ── 파라미터 ────────────────────────────────────────────────────────
ARM_JOINTS   = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
GRIPPER_JOINT = "joint7"
# HOME_POS     = [0.0, 0.5, -0.4, 0.0, 0.0, 0.0]
# HOME_POS     = [0.0, 0.3, 0.4, 0.0, 0.0, 0.0]
HOME_POS     = [0.0, 0.5, 0.0, 0.0, 0.0, 0.0] # 화면을 더 넓게 보기
GRIPPER_OPEN = 0.035
GRIPPER_CLOSED = 0.0
TRAJ_TOPIC   = "/piper_joint_trajectory_controller/joint_trajectory"
TIMEOUT_SEC  = 30.0
TRAJ_DUR_SEC = 2.0


class ArmHomeInitNode(Node):
    def __init__(self) -> None:
        super().__init__(
            "arm_home_init",
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    "use_sim_time",
                    rclpy.parameter.Parameter.Type.BOOL,
                    True,
                )
            ],
        )
        self._joints_received = False
        self._pub = self.create_publisher(JointTrajectory, TRAJ_TOPIC, 1)
        self.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.get_logger().info("[arm_home_init] Waiting for joint_states + sim_time sync...")

    def _on_js(self, msg: JointState) -> None:
        self._joints_received = True

    def ready(self) -> bool:
        sim_sec = self.get_clock().now().nanoseconds // 1_000_000_000
        return self._joints_received and sim_sec > 0

    def send_home(self) -> None:
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = ARM_JOINTS + [GRIPPER_JOINT]

        pt = JointTrajectoryPoint()
        # pt.positions = [float(v) for v in HOME_POS] + [GRIPPER_OPEN]
        pt.positions = [float(v) for v in HOME_POS] + [GRIPPER_CLOSED]
        sec = int(TRAJ_DUR_SEC)
        pt.time_from_start = Duration(sec=sec, nanosec=int((TRAJ_DUR_SEC - sec) * 1e9))
        msg.points = [pt]

        self._pub.publish(msg)
        sim_sec = self.get_clock().now().nanoseconds // 1_000_000_000
        self.get_logger().info(
            f"[arm_home_init] Home position sent (sim_time={sim_sec}s): {HOME_POS}  gripper={GRIPPER_CLOSED:.3f}"
        )


def main() -> None:
    rclpy.init()
    node = ArmHomeInitNode()

    deadline = time.time() + TIMEOUT_SEC
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.ready():
            break
    else:
        node.get_logger().warning(
            "[arm_home_init] Timeout waiting for joint_states — sending home anyway."
        )

    # 한 번 더 spin하여 클럭을 확실히 받은 후 발행
    rclpy.spin_once(node, timeout_sec=0.2)
    node.send_home()

    # 메시지가 실제로 전달될 때까지 잠깐 대기
    deadline2 = time.time() + 1.0
    while time.time() < deadline2:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
