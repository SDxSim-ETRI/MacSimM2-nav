# MacSimM2-nav

**MuJoCo based Actuation & Control Simulator for SDx — Mobile Manipulator**

> **MacSim** — **M**uJoCo based **A**ctuation & **C**ontrol **Sim**ulator for SDx.
> MuJoCo 물리 엔진 위에서 구동·제어를 다루는 시뮬레이터이며, SDx(Software-Defined everything)
> 관점의 소프트웨어 정의 로보틱스를 지향합니다.
> **M2** — **M**obile **M**anipulator. 대상 플랫폼이 이동 베이스 + 로봇팔임을 나타냅니다.

MuJoCo로 시뮬레이션되는 **Husky A300 이동 베이스 + AgileX Piper 6-DOF 로봇팔**을 AWS RoboMaker small-house 실내 환경에 스폰하고, `ros2_control` 위에서 **키보드 teleop**과 **SLAM + Nav2 자율주행**을 실행하는 ROS 2 Humble 워크스페이스입니다(자연어 미션을 LLM으로 계획+실행 및 카메라 영상을 YOLO/VLM으로 해석하는 패키지는 이 패키지에서 제외).

![SLAM 맵을 그리면서 Nav2 목표 지점으로 주행하는 모습](husky_piper_mujoco/media/sample_goto.gif)

> 왼쪽: RViz에서 SLAM으로 맵 작성과 경로 계획 · 오른쪽: MuJoCo 시뮬레이션에서 small-house를 주행하는 Husky A300 + Piper

---

## 주요 기능

| 영역 | 내용 | 적용 여부 |
|------|------|------|
| **로봇** | Husky-A300 4WD 스키드 스티어 베이스 + Piper 6-DOF 팔 + 2-DOF 그리퍼 | Y |
| **물리** | MuJoCo 3.2.7, `simulation_frequency: 500Hz`, `real_time_factor: 1.0` | Y |
| **제어** | `ros2_control` (`diff_drive_controller`, `joint_trajectory_controller`) | Y |
| **센서** | 2D LiDAR, RGB-D 카메라 3대, IMU, joint state (+ 렌더러 동기화용 `/mujoco/scene_state` body world 자세 60Hz, `/mujoco/joint_qpos` 100Hz) | Y |
| **내비게이션** | Nav2 + SLAM Toolbox(온라인 맵핑) 또는 AMCL(저장된 맵) + `robot_localization` EKF | Y |
| **미션 실행** | 자연어 미션 → LLM 플래너 → unit action 시퀀스(`navigate_to`, `find`, `pick`, `place`, `wait`, `report`) | `N` |
| **카메라 인지** | YOLO 객체 탐지(`yolo26m.pt`) + VLM 장면 설명/VQA(`qwen2.5vl:7b`)를 토픽으로 발행 | `N` |
| **환경** | AWS RoboMaker small house | Y |

## 구성

| 패키지 | 역할 |
|---|---|
| `mujoco_sim_msgs` | MuJoCo body 자세 조회/설정 서비스와 씬 상태 메시지 정의 |
| `mujoco_ros2_control` | MuJoCo ↔ `ros2_control` 하드웨어 인터페이스와 센서 플러그인(LiDAR, RGB-D, IMU). [dfki-ric/mujoco_ros2_control](https://github.com/dfki-ric/mujoco_ros2_control)(BSD-3-Clause)을 수정한 버전 |
| `husky_piper_mujoco` | 로봇·환경 MJCF/URDF 에셋, 컨트롤러·EKF·SLAM·Nav2 설정, 메인 런치 `husky_nav2.launch.py` |

## 요구 사항

- Ubuntu 22.04, ROS 2 Humble
- 의존 패키지: `rosdep install --from-paths src --ignore-src -y`
- MuJoCo는 `mujoco_ros2_control` 빌드 시 CMake FetchContent로 자동으로 받습니다(3.2.7, 네트워크 필요).

## 빌드

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone --recursive https://github.com/SDxSim-ETRI/MacSimM2-nav.git MacSimM2-nav
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

MuJoCo 물리 성능을 위해 `Release` 빌드를 권장합니다.

### small-house 아레나 (git submodule)

환경 에셋 `husky_piper_mujoco/entity/arenas/aws-robomaker-small-house-world-mujoco/`는 별도 리포 [aws-robomaker-small-house-world-mujoco](https://github.com/SDxSim-ETRI/aws-robomaker-small-house-world-mujoco)를 git submodule로 포함합니다. `--recursive` 없이 clone했다면 빌드 전에 받아야 합니다. 받지 않으면 런치할 때 MuJoCo가 `small_house.xml`을 찾지 못해 실패합니다.

```bash
cd ~/ros2_ws/src/MacSimM2-nav
git submodule update --init --recursive
```

이후 원격 변경을 받을 때도 `git pull && git submodule update --init --recursive`로 아레나를 메인 리포가 가리키는 커밋에 맞춥니다.

## 실행

```bash
# 시뮬레이션 + EKF + SLAM + Nav2 + RViz
ros2 launch husky_piper_mujoco husky_nav2.launch.py slam:=true
```

| 인자 | 설명 |
|---|---|
| `slam:=false use_amcl:=true map:=<map.yaml>` | 저장된 맵으로 로컬라이제이션 (`husky_piper_mujoco/maps/small-house.yaml` 제공) |
| `headless:=true` | MuJoCo 뷰어와 RViz를 끕니다(오프스크린 렌더용 디스플레이는 여전히 필요) |
| `nav:=false` | EKF/SLAM/Nav2/RViz 없이 시뮬레이터와 컨트롤러만 |
| `real_time_factor:=<값>` | 시뮬레이션 속도 배율 |

### 키보드 teleop

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args --remap cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
```

### 내비게이션 목표

RViz의 **Nav2 Goal** 버튼으로 지정하거나:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: -2.0, y: -1.7}, orientation: {w: 1.0}}}}"
```

토픽, 컨트롤러, 그리퍼 제어, 트러블슈팅은 [`husky_piper_mujoco/README.md`](husky_piper_mujoco/README.md)를 참고하세요.

## 라이선스

- 이 리포의 자체 코드: [MIT](LICENSE)
- `mujoco_ros2_control/`: BSD-3-Clause (원 저작권 DFKI GmbH, 수정 내역은 각 파일 헤더의 `[Modifications]`)
- 로봇·환경 에셋: 각 원본 라이선스 — [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)
- small-house 아레나(submodule): MIT-0 (AWS) — 아레나 리포의 `LICENSE`
