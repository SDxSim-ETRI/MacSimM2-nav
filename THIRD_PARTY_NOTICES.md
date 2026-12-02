# Third-Party Notices

이 리포에는 서드파티 소스 코드와 3D 에셋이 포함되어 있습니다. 각 구성 요소는 아래 원본 라이선스를 따르며, 리포 루트의 MIT 라이선스는 이들에 적용되지 않습니다.


## 소스 코드

### mujoco_ros2_control
- 경로: `mujoco_ros2_control/`
- 원본: https://github.com/dfki-ric/mujoco_ros2_control (base `v1.0.0`, `dbc0992`)
- 라이선스: BSD-3-Clause — `mujoco_ros2_control/LICENSE`, `mujoco_ros2_control/mujoco_ros2_control/LICENSE`
- 저작권: Copyright (c) 2023-2025, DFKI GmbH, Robotics Innovation Center
- 수정: ETRI가 수정한 파일마다 헤더에 `[Modifications]` 블록으로 날짜·내용을 표시했습니다.
- 원본의 `examples/` 디렉터리(GPL-3 예제 패키지)는 이 배포본에 포함하지 않았습니다.

## 3D 에셋 (`husky_piper_mujoco/entity/`)

| 경로 | 원본 | 라이선스 |
|---|---|---|
| `arenas/aws-robomaker-small-house-world-mujoco/` (git submodule → [aws-robomaker-small-house-world-mujoco](https://github.com/SDxSim-ETRI/aws-robomaker-small-house-world-mujoco)) | [aws-robotics/aws-robomaker-small-house-world](https://github.com/aws-robotics/aws-robomaker-small-house-world) (ros2 브랜치)를 MuJoCo MJCF로 변환하고 충돌 메시를 볼록 조각으로 분할·관성 재계산함 | MIT-0, Copyright 2019 Amazon.com, Inc. or its affiliates — 폴더 내 `LICENSE` |
| `robots/Husky-A300/meshes/a300/` | [clearpathrobotics/clearpath_common](https://github.com/clearpathrobotics/clearpath_common) (일부 .dae → .obj 변환) | BSD-3-Clause, Copyright (c) 2023, clearpathrobotics — 폴더 내 `LICENSE` |
| `robots/Husky-A300/meshes/sick_scan_xd/` | [SICKAG/sick_scan_xd](https://github.com/SICKAG/sick_scan_xd) `meshes/sick_tim_5xx.stl` (무수정) | Apache-2.0 — 폴더 내 `LICENSE`, `NOTICE` |
| `robots/Husky-A300/meshes/realsense2/` | [realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros) (구 IntelRealSense) `d435.dae` → OBJ 변환, 충돌 메시 파생 | Apache-2.0 — 폴더 내 `LICENSE`, `NOTICE`(변경 내역) |
| `robots/Husky-A300/meshes/piper/` | [agilexrobotics/piper_ros](https://github.com/agilexrobotics/piper_ros) | MIT, Copyright (c) 2024 RosenYin — 폴더 내 `LICENSE` |
| `robots/Husky-A300/meshes/roas/` | 자체 제작 마운트·프레임 메시 (ETRI) | BSD-3-Clause, Copyright (c) 2026, ETRI — 폴더 내 `LICENSE` |
| `robots/agilex_piper/` | AgileX PiPER MJCF (RosenYin), [agilexrobotics/Piper_ros](https://github.com/agilexrobotics/Piper_ros) 모델에서 파생 | MIT, Copyright (c) 2024 RosenYin — `robots/agilex_piper/LICENSE` |

BSD/Apache 라이선스 에셋을 재배포할 때는 원본의 저작권 고지와 라이선스 전문을 함께 제공해야 합니다. 각 에셋 디렉터리에 원본 LICENSE 전문(및 변경 내역 NOTICE)을 함께 두었습니다.
