# Husky + Piper Simulator

MuJoCo 기반 Husky-A300 로봇과 Piper 로봇팔 통합 시뮬레이션 패키지입니다.

## 개요

본 패키지는 다음을 제공합니다:

- **Husky-A300**: 4WD 이동 로봇 (differential drive)
- **Piper 로봇팔**: 6-DOF 조작 로봇팔 + 2-DOF 그리퍼
- **MuJoCo 시뮬레이션**: 고속, 정확한 물리 엔진
- **ROS 2 제어**: ros2_control 프레임워크 기반 통합 제어
- **Nav2 네비게이션**: 자동 경로 계획 및 이동
- **SLAM 기반 맵핑**: Slam Toolbox를 이용한 실시간 맵 생성
- **센서**: LiDAR, RGB-D 카메라, IMU 등 다양한 센서 지원

## 설치

### 필수 요구사항

- ROS 2 Humble 이상
- Python 3.10+
- MuJoCo 3.0+

### 빌드

```bash
cd ~/ros2_ws
colcon build --packages-select mujoco_sim_msgs mujoco_ros2_control husky_piper_mujoco \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## 사용 방법

### 1. 시뮬레이션 + Nav2 스택 실행 (권장)

**Terminal 1: 메인 시뮬레이션 + 네비게이션 스택**

```bash
ros2 launch husky_piper_mujoco husky_nav2.launch.py slam:=true
```

옵션:
- `slam:=true` - SLAM으로 실시간 맵 생성 (기본값)
- `slam:=false` - 저장된 맵 사용
- `use_amcl:=true` - AMCL 로컬라이제이션 활성화
- `map:=/path/to/map.yaml` - 사용할 맵 파일 경로

**Terminal 2: RViz 시각화** (자동 실행됨)

```bash
# 또는 별도로 실행
rviz2 -d $(ros2 pkg prefix husky_piper_mujoco)/share/husky_piper_mujoco/config/husky_piper.rviz
```

### 2. 네비게이션 목표 설정

```bash
# 네비게이션 목표 퍼블리시
ros2 action send_goal nav2_msgs/action/NavigateToPose navigate_to_pose_action_server \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

또는 RViz에서 "Nav2 Goal" 버튼으로 클릭 지정.

### 3. 로봇 제어

#### 텔레오퍼레이션 (키보드)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args --remap cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
```

#### 그리퍼 제어

```bash
# 그리퍼 열기 (명령값: -1.0)
ros2 topic pub /piper_hand_controller/commands trajectory_msgs/msg/JointTrajectory \
  "{header: {frame_id: 'piper_hand'}, joint_names: ['finger_joint1', 'finger_joint2'], points: [{positions: [-1.0, -1.0], time_from_start: {sec: 1}}]}"

# 그리퍼 닫기 (명령값: 0.0)
ros2 topic pub /piper_hand_controller/commands trajectory_msgs/msg/JointTrajectory \
  "{header: {frame_id: 'piper_hand'}, joint_names: ['finger_joint1', 'finger_joint2'], points: [{positions: [0.0, 0.0], time_from_start: {sec: 1}}]}"
```

## 주요 토픽

### 센서 데이터

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/scan` | `sensor_msgs/LaserScan` | LiDAR 스캔 데이터 (25Hz) |
| `/frame_camera/color/image_raw` | `sensor_msgs/Image` | RGB 카메라 이미지 |
| `/frame_camera/depth/image_rect_raw` | `sensor_msgs/Image` | 깊이 맵 (Depth) |
| `/imu` | `sensor_msgs/Imu` | IMU 센서 데이터 |
| `/mujoco/joint_qpos` | `std_msgs/Float64MultiArray` | 조인트 위치 배열 (100Hz) |
| `/mujoco/scene_schema` | `mujoco_sim_msgs/SceneSchema` | body 이름/부모/가동 여부 배열 (transient_local, 1회) |
| `/mujoco/scene_state` | `mujoco_sim_msgs/SceneState` | 모든 body의 world 자세+속도 (60Hz sim time, best_effort) — 렌더러 동기화용 |

### 제어 명령

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/diff_drive_controller/cmd_vel_unstamped` | `geometry_msgs/Twist` | 이동 로봇 속도 명령 |
| `/piper_joint_trajectory_controller/commands` | `trajectory_msgs/JointTrajectory` | 로봇팔 궤적 제어 |
| `/piper_hand_controller/commands` | `trajectory_msgs/JointTrajectory` | 그리퍼 제어 |

### 내비게이션

| 토픽 | 타입 | 설명 |
|------|------|------|
| `/map` | `nav_msgs/OccupancyGrid` | 점유 그리드 맵 |
| `/odom` | `nav_msgs/Odometry` | 오도메트리 데이터 |
| `/tf` | `tf2_msgs/TFMessage` | 변환 트리 (TF) |

## 패키지 구조

```
husky_piper_mujoco/
├── README.md                          # 본 파일
├── package.xml                        # ROS 2 패키지 정의
├── setup.py                           # Python 설치 스크립트
├── config/
│   ├── husky_piper_controllers.yaml   # 제어기 설정
│   ├── nav2_params.yaml               # Nav2 파라미터
│   ├── slam_toolbox_params.yaml       # SLAM 설정
│   ├── ekf.yaml                       # EKF 필터 설정
│   ├── nav2.rviz                      # 런치가 띄우는 RViz 설정 파일
│   └── husky_piper.rviz               # 예전 RViz 설정 (nav2.rviz 없을 때 fallback)
├── launch/
│   └── husky_nav2.launch.py           # 메인 런치 파일
├── urdf/
│   ├── husky.urdf                     # Husky 로봇 URDF (실제 수정 금지)
│   └── piper.urdf                     # Piper 로봇팔 URDF (자동 생성)
├── entity/
│   ├── arenas/                        # 시뮬레이션 환경 정의
│   └── robots/                        # 로봇 메시 및 MuJoCo 모델
└── scripts/                           # 유틸리티 스크립트
```

## 고급 기능

### 맵 저장 및 로드

```bash
# 맵 저장 (Nav2 형식)
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# SLAM Toolbox 맵 저장 (재개 가능)
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "name: {data: '$HOME/maps/my_map'}"

# 저장된 맵 사용
ros2 launch husky_piper_mujoco husky_nav2.launch.py slam:=false use_amcl:=true \
  map:=$HOME/maps/my_map.yaml
```

### 마이그레이션 (세계 좌표)

```bash
# SLAM에서 맵 기준점 변경
ros2 service call /slam_toolbox/update_map \
  slam_toolbox/srv/UpdateMapOptions '{value: 1}'
```

### 조인트 데이터 모니터링

```bash
# 100Hz로 퍼블리시되는 조인트 qpos 확인
ros2 topic hz /mujoco/joint_qpos
ros2 topic echo /mujoco/joint_qpos --once

# body world 자세/속도 (렌더러 동기화용). 상태 토픽은 best_effort라 구독측도 sensor-data QoS로
ros2 topic echo /mujoco/scene_schema --once      # body 이름 배열 (인덱스 = body id)
ros2 topic hz /mujoco/scene_state
```

## 트러블슈팅

### 시뮬레이션이 느림

1. **GPU 사용 확인**
   ```bash
   nvidia-smi  # CUDA 가용성 확인
   ```

2. **실시간 팩터 확인**
   ```bash
   ros2 param get /mujoco_ros2_control real_time_factor
   ```

3. **시뮬레이션 주파수 조정** (config/husky_piper_controllers.yaml)
   ```yaml
   simulation_frequency: 500  # 기본값, 낮추면 빠름
   ```

### 로봇이 움직이지 않음

```bash
# 제어기 상태 확인
ros2 service call /controller_manager/list_controllers \
  controller_manager_msgs/srv/ListControllers

# 제어기 로드
ros2 service call /controller_manager/load_controller \
  controller_manager_msgs/srv/LoadController "{name: 'diff_drive_controller'}"

# 제어기 시작
ros2 service call /controller_manager/switch_controller \
  controller_manager_msgs/srv/SwitchController \
  "{start_controllers: ['diff_drive_controller'], stop_controllers: []}"
```

### SLAM이 발산함

1. LiDAR 스캔 주파수 확인: 최소 25Hz 이상
2. `slam_toolbox_params.yaml`에서 매개변수 조정
3. 맵 품질 확인: `/map` 토픽 시각화

### 메모리 부족

- 이미지 해상도 낮추기 (config 수정)
- 맵 해상도 조정: `map_server` QoS 설정 변경

## 참고 자료

- [MuJoCo 공식 문서](https://mujoco.readthedocs.io/)
- [ROS 2 제어 시스템](https://control.ros.org/)
- [Nav2 네비게이션](https://navigation.ros.org/)
- [SLAM Toolbox](https://github.com/StanleyInnovation/slam_toolbox)

## 라이선스

패키지 코드는 MIT 라이선스(리포 루트 `LICENSE`)입니다. `entity/`의 로봇·환경 에셋은 각 원본 라이선스를 따릅니다 — 루트 `THIRD_PARTY_NOTICES.md` 참고.

## 유지보수

유지보수: greatk-gndr

## 버전 기록

- **v0.0.0** (2026-07-28): 초기 릴리스
  - Husky + Piper 통합 시뮬레이션
  - 조인트 상태 센서 (100Hz) 추가
