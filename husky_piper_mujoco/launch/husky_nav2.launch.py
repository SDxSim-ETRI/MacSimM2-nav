import os
import sys
import subprocess
import xml.etree.ElementTree as ET
import yaml
import re

from ament_index_python import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    RegisterEventHandler,
    OpaqueFunction,
    ExecuteLocal
)
from launch.event_handlers import OnExecutionComplete, OnProcessStart, OnProcessExit
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_ros2_control_xml(mjcf_file: str, urdf_file: str, controller_yaml_file: str) -> str:
    """Generate ros2_control URDF section dynamically from MJCF and controller config.
    
    Args:
        mjcf_file: Path to MJCF XML file
        urdf_file: Path to URDF file (to check for mimic joints)
        controller_yaml_file: Path to controller configuration YAML
    
    Returns:
        ros2_control XML string
    """
    # Parse MJCF to find all joints
    try:
        mjcf_tree = ET.parse(mjcf_file)
        mjcf_root = mjcf_tree.getroot()
        mjcf_joints = set()
        for joint in mjcf_root.findall('.//joint'):
            joint_name = joint.get('name')
            if joint_name:
                mjcf_joints.add(joint_name)
    except Exception as e:
        print(f"Warning: Could not parse MJCF file: {e}")
        mjcf_joints = set()
    
    # Parse URDF to find mimic joints
    mimic_joints = set()
    if os.path.exists(urdf_file):
        try:
            urdf_tree = ET.parse(urdf_file)
            urdf_root = urdf_tree.getroot()
            for joint in urdf_root.findall('.//joint'):
                if joint.find('mimic') is not None:
                    joint_name = joint.get('name')
                    if joint_name:
                        mimic_joints.add(joint_name)
        except Exception as e:
            print(f"Warning: Could not parse URDF file: {e}")
    
    # Parse controller YAML to find which joints need which interfaces
    joint_interfaces = {}
    try:
        with open(controller_yaml_file, 'r') as f:
            controller_config = yaml.safe_load(f)
        
        # Iterate through all controller configurations
        for key, value in controller_config.items():
            if key == 'controller_manager':
                continue
            if isinstance(value, dict) and 'ros__parameters' in value:
                params = value['ros__parameters']
                joints = params.get('joints', [])
                cmd_interfaces = params.get('command_interfaces', [])
                state_interfaces = params.get('state_interfaces', [])
                
                for joint in joints:
                    if joint not in joint_interfaces:
                        joint_interfaces[joint] = {
                            'command': set(),
                            'state': set()
                        }
                    joint_interfaces[joint]['command'].update(cmd_interfaces)
                    joint_interfaces[joint]['state'].update(state_interfaces)
    except Exception as e:
        print(f"Warning: Could not parse controller YAML: {e}")
    
    # Add mimic joints with only state interface
    for mimic_joint in mimic_joints:
        if mimic_joint in mjcf_joints:
            if mimic_joint not in joint_interfaces:
                joint_interfaces[mimic_joint] = {
                    'command': set(),
                    'state': {'position'}
                }
    
    # Generate XML
    xml_lines = ['  <ros2_control name="MujocoSystem" type="system">']
    xml_lines.append('    <hardware>')
    xml_lines.append('      <plugin>mujoco_ros2_control/MujocoSystem</plugin>')
    xml_lines.append('    </hardware>')
    xml_lines.append('')
    
    # Sort joints for consistent output
    for joint_name in sorted(joint_interfaces.keys()):
        interfaces = joint_interfaces[joint_name]
        xml_lines.append(f'    <joint name="{joint_name}">')
        
        # Add command interfaces
        for cmd_if in sorted(interfaces['command']):
            xml_lines.append(f'      <command_interface name="{cmd_if}"/>')
        
        # Add state interfaces
        for state_if in sorted(interfaces['state']):
            xml_lines.append(f'      <state_interface name="{state_if}"/>')
        
        xml_lines.append('    </joint>')
    
    xml_lines.append('  </ros2_control>')
    return '\n'.join(xml_lines)


def create_nodes(context: LaunchContext):
    namespace = ""

    # Fetch launch configurations
    rviz = LaunchConfiguration("rviz")
    use_slam = LaunchConfiguration("slam")
    use_amcl = LaunchConfiguration("use_amcl")

    # headless=true : MuJoCo 뷰어 창과 RViz를 모두 띄우지 않습니다.
    # OpaqueFunction 안이므로 여기서 평문 bool로 확정해 둡니다.
    headless = LaunchConfiguration("headless").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    real_time_factor = float(
        LaunchConfiguration("real_time_factor").perform(context)
    )
    # world: entity/<world>_husky.xml 을 런타임 모델로 쓴다 (small-house).
    # nav=false: EKF/SLAM/Nav2/RViz 를 띄우지 않는다 — 시뮬 + 컨트롤러 + arm home 까지만.
    #   주행 없이 시뮬레이터와 컨트롤러만 쓰는 용도.
    world = LaunchConfiguration("world").perform(context).strip()
    use_nav = LaunchConfiguration("nav").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    print(
        f"[INFO] headless={headless}, real_time_factor={real_time_factor}, "
        f"world={world}, nav={use_nav}"
    )

    # URDF 파일 경로
    husky_piper_urdf = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "entity/robots",
        "husky_piper.urdf",
    )
    
    # Controller configuration file path
    ros2_control_params_file = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "husky_piper_controllers.yaml",
    )

    # Nav2 configuration files
    nav2_params = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "nav2_params.yaml"
    )
    
    slam_params = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "slam_toolbox_params.yaml"
    )

    # robot_localization EKF: 바퀴 오도메트리 + IMU 자이로 융합 (스키드 스티어 yaw 보정)
    ekf_params = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "ekf.yaml"
    )

    # Full path to robot model (for URDF generation)
    mujoco_model_file = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "entity",
        f"{world}_husky.xml",
    )
    if not os.path.exists(mujoco_model_file):
        raise RuntimeError(
            f"world:={world} 에 해당하는 런타임 모델이 없습니다: {mujoco_model_file} "
            "(entity/<world>_husky.xml — small-house)"
        )

    # birdview 카메라(시연 영상 녹화용) 노드 전용 파라미터 -- /birdview 스코프라
    # frame_camera/gripper_camera 해상도(정책 관측 규약)에는 영향 없음.
    birdview_camera_params = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "birdview_camera.yaml",
    )

    # Generate ros2_control section dynamically
    ros2_control_section = generate_ros2_control_xml(
        mujoco_model_file,
        husky_piper_urdf,
        ros2_control_params_file
    )

    # Load URDF file content and inject ros2_control section
    robot_description_content = None
    try:
        with open(husky_piper_urdf, 'r', encoding='utf-8') as f:
            urdf_visual = f.read()
        
        # Insert ros2_control section before </robot>
        if '</robot>' in urdf_visual:
            robot_description_content = urdf_visual.replace('</robot>', ros2_control_section + '\n</robot>')
            print("[INFO] Successfully injected ros2_control section into URDF")
        else:
            print("[ERROR] Could not find </robot> tag in URDF file")
            robot_description_content = None
    except Exception as e:
        print(f"[ERROR] Failed to process URDF: {e}")
        robot_description_content = None
    
    if robot_description_content is None:
        print("[ERROR] Failed to generate robot_description. Launch will fail.")
        robot_description_content = ""

    robot_description = {
        'robot_description': robot_description_content
    }
    
    # Define the mujoco node (MJCF 파일을 직접 사용)
    mujoco = Node(
        package="mujoco_ros2_control",
        executable="mujoco_ros2_control",
        namespace=namespace,
        parameters=[
            robot_description,
            ros2_control_params_file,
            # {"use_sim_time": True},
            {"simulation_frequency": 500.0},
            # 파라미터 이름은 real_time_factor 입니다(mujoco_ros2_control_parameters.yaml).
            # 이전의 "realtime_factor"는 선언되지 않은 이름이라 조용히 무시되고 있었습니다.
            {"real_time_factor": real_time_factor},
            {"robot_model_path": mujoco_model_file},
            {"show_gui": not headless},
            birdview_camera_params,
        ],
        remappings=[
            ('/controller_manager/robot_description', '/robot_description'),
        ]
    )
    
    # Robot State Publisher - TF를 발행
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
        remappings=[
            ('/robot_description', '/robot_description'),
        ]
    )

    # Define the load_joint_state_broadcaster node
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            ["/", "controller_manager"],
        ],
        # parameters=[{"use_sim_time": True}],
    )

    piper_joint_trajectory_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "piper_joint_trajectory_controller",
            "--controller-manager",
            ["/", "controller_manager"]
        ],
        namespace="/",
        # parameters=[{"use_sim_time": True}],
    )

    husky_position_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["husky_position_controller",
                   "--controller-manager",
                   ["/", "controller_manager"]],
        namespace="/",
        # parameters=[{"use_sim_time": True}],
    )
    
    diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller",
                   "--controller-manager",
                   ["/", "controller_manager"]],
        namespace="/",
        # parameters=[{"use_sim_time": True}],
    )

    # robot_localization EKF
    # 입력: /diff_drive_controller/odom (바퀴 vx) + /base_link_imu_sensor/imu (자이로 vyaw)
    # 출력: odom->base_link TF + /odom (=/odometry/filtered remap, Nav2가 소비)
    # 스키드 스티어 회전 시 바퀴 슬립으로 인한 yaw 오차를 자이로로 보정 → 지도 겹침 방지.
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_params, {"use_sim_time": True}],
        remappings=[("/odometry/filtered", "/odom")],
    )

    # ====================
    # Nav2 Stack
    # ====================
    
    # SLAM Toolbox for online mapping
    slam_node = Node(
        condition=IfCondition(use_slam),
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            slam_params,
            {'use_sim_time': True}
        ],
    )
    
    # Nav2 Lifecycle Manager for Localization (AMCL)
    nav2_localization_lifecycle_manager = Node(
        condition=IfCondition(LaunchConfiguration("use_amcl")),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': ['map_server', 'amcl']}
        ]
    )
    
    # AMCL Node
    amcl_node = Node(
        condition=IfCondition(LaunchConfiguration("use_amcl")),
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params]
    )
    
    # Map Server Node
    map_server_node = Node(
        condition=IfCondition(LaunchConfiguration("use_amcl")),
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'yaml_filename': LaunchConfiguration("map")}
        ]
    )
    
    # Nav2 Lifecycle Manager for Navigation
    nav2_navigation_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'autostart': True},
            {'node_names': [
                'controller_server',
                'planner_server',
                'smoother_server',
                'behavior_server',
                'bt_navigator',
                'waypoint_follower',
                'velocity_smoother'
            ]}
        ]
    )
    
    # Controller Server
    # cmd_vel → /cmd_vel_nav: velocity_smoother 를 경유한 후 diff_drive_controller 로 전달
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[nav2_params],
        remappings=[
            ('/cmd_vel', '/cmd_vel_nav')
        ]
    )
    
    # Planner Server
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params]
    )
    
    # Behavior Server
    # recovery 동작(spin, backup 등)의 cmd_vel 도 velocity_smoother 를 경유
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        output='screen',
        parameters=[nav2_params],
        remappings=[
            ('/cmd_vel', '/cmd_vel_nav')
        ]
    )
    
    # BT Navigator
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[nav2_params]
    )
    
    # Waypoint Follower
    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[nav2_params]
    )
    
    # Smoother Server (경로 스무딩 - BT의 smooth_path_action_bt_node 에서 사용)
    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[nav2_params]
    )

    # Velocity Smoother
    # /cmd_vel_nav 로 들어온 속도 명령을 스무딩 후 diff_drive_controller 로 전달
    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[nav2_params],
        remappings=[
            ('/cmd_vel', '/cmd_vel_nav'),
            ('/cmd_vel_smoothed', '/diff_drive_controller/cmd_vel_unstamped')
        ]
    )
    
    # RViz with Nav2 panel
    rviz_config_file = os.path.join(
        get_package_share_directory("husky_piper_mujoco"),
        "config",
        "nav2.rviz",
    )

    # nav2.rviz가 설치돼 있지 않으면 소스에 있는 husky_piper.rviz를 씁니다.
    # (예전 fallback이던 default.rviz는 소스에 없는 파일이라, RViz에서 저장하면
    #  install/에만 생겼다가 클린 빌드 때 사라졌습니다. 레이아웃은 소스
    #  config/nav2.rviz에 두고 --symlink-install로 빌드해야 저장이 소스에 남습니다.)
    if not os.path.exists(rviz_config_file):
        rviz_config_file = os.path.join(
            get_package_share_directory("husky_piper_mujoco"),
            "config",
            "husky_piper.rviz",
        )
    
    # headless=true면 rviz 인자와 무관하게 RViz를 띄우지 않습니다.
    rviz_condition = IfCondition("false") if headless else IfCondition(rviz)

    rviz_node = Node(
        condition=rviz_condition,
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            {"use_sim_time": True},
        ],
    )

    # =================================================================
    # MuJoCo Rangefinder to LaserScan converter
    # DEPRECATED: Now handled natively by mujoco_ros2_control LIDAR sensor plugin
    # The LIDAR sensor is automatically published by mujoco_ros2_sensors
    # Topic: /lidar_lidar_sensor/scan -> remapped to /scan
    # =================================================================
    # lidar_converter = Node(
    #     package='husky_piper_mujoco',
    #     executable='mujoco_lidar_publisher.py',
    #     name='lidar_publisher',
    #     output='screen',
    #     parameters=[
    #         {'use_sim_time': True},
    #         {'sensor_name': 'lidar_sensor'},
    #         {'frame_id': 'laser_frame'},
    #         {'publish_rate': 10.0},
    #         {'num_rays': 271},
    #         {'angle_min': -2.35619},
    #         {'angle_max': 2.35619},
    #         {'range_min': 0.5},
    #         {'range_max': 10.0}
    #     ],
    # )

    # Step 1: Start controllers as soon as MuJoCo is running.
    load_controllers = RegisterEventHandler(
        OnProcessStart(
            target_action=mujoco,
            on_start=[
                LogInfo(msg="MuJoCo started. Loading controllers..."),
                load_joint_state_broadcaster,
                piper_joint_trajectory_controller,
            ],
        )
    )

    # arm_home_init: piper_joint_trajectory_controller spawner 완료 후 홈 포지션으로 이동
    arm_home_init = Node(
        package="husky_piper_mujoco",
        executable="arm_home_init.py",
        name="arm_home_init",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    load_arm_home = RegisterEventHandler(
        OnProcessExit(
            target_action=piper_joint_trajectory_controller,
            on_exit=[
                LogInfo(msg="piper_joint_trajectory_controller ready. Sending arm to home position..."),
                arm_home_init,
            ],
        )
    )

    # Step 2: Start diff_drive_controller after joint_state_broadcaster is active.
    # This controller publishes the critical odom->base_link TF transform.
    load_diff_drive = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[
                LogInfo(msg="joint_state_broadcaster ready. Loading diff_drive_controller..."),
                diff_drive_controller,
            ],
        )
    )

    # Step 3: Start LIDAR + Nav2 stack only after diff_drive_controller spawner exits.
    # At this point the full TF chain (odom->base_link->laser_frame) is publishing.
    navigation_actions = [
        LogInfo(msg="diff_drive_controller ready. Starting EKF, LIDAR, SLAM and Nav2 stack..."),

        # LIDAR sensor is now published automatically by mujoco_ros2_control
        # No need for separate lidar_converter node

        # robot_localization EKF: odom->base_link TF 발행 (SLAM보다 먼저 시작)
        ekf_node,

        # SLAM or Localization
        slam_node,
        map_server_node,
        amcl_node,
        nav2_localization_lifecycle_manager,

        # Nav2 Navigation Stack
        controller_server,
        planner_server,
        smoother_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        nav2_navigation_lifecycle_manager,

        # Visualization
        rviz_node,
    ]
    if not use_nav:
        navigation_actions = [
            LogInfo(msg="nav=false: EKF/SLAM/Nav2/RViz 를 띄우지 않습니다 (시뮬 + 컨트롤러만)."),
        ]
    load_navigation_stack = RegisterEventHandler(
        OnProcessExit(
            target_action=diff_drive_controller,
            on_exit=navigation_actions,
        )
    )

    # Static transform: world -> map (identity, required for RViz TF chain)
    # Nav2/SLAM publishes map->odom->base_link. Without world->map, the 'world'
    # frame is isolated and causes intermittent TF warnings in RViz.
    # Do NOT use use_sim_time=True: static_transform_publisher would wait for
    # /clock before publishing, causing an initial TF gap.
    world_to_map_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_map_broadcaster",
        arguments=["0", "0", "0", "0", "0", "0", "world", "map"],
    )

    # Return the nodes and handlers
    return [
        robot_state_publisher,
        world_to_map_tf,
        mujoco,
        load_controllers,
        load_arm_home,
        load_diff_drive,
        load_navigation_stack
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='',
            description='Top-level namespace'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2 with Nav2 panel'
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='true',
            description='Use SLAM Toolbox for online mapping (true) or AMCL for localization (false)'
        ),
        DeclareLaunchArgument(
            'use_amcl',
            default_value='false',
            description='Use AMCL for localization with pre-built map'
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Full path to map yaml file (required when use_amcl=true)'
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            choices=['true', 'false'],
            description=(
                'Run without any window: MuJoCo viewer off (show_gui=false) and RViz off. '
                'MJCF에 <camera>가 남아 있으면 offscreen 렌더용 GL 컨텍스트가 여전히 '
                '필요하므로 xvfb-run 등 디스플레이가 있어야 합니다.'
            )
        ),
        DeclareLaunchArgument(
            'world',
            default_value='small-house',
            description=(
                '런타임 MJCF 선택: entity/<world>_husky.xml. '
                'small-house(기본, 집 전체)'
            )
        ),
        DeclareLaunchArgument(
            'nav',
            default_value='true',
            choices=['true', 'false'],
            description=(
                'false 면 EKF/SLAM/Nav2/RViz 를 띄우지 않습니다 (MuJoCo + 컨트롤러 + arm home 만). '
                '주행 없이 시뮬레이터와 컨트롤러만 쓸 때.'
            )
        ),
        DeclareLaunchArgument(
            'real_time_factor',
            default_value='1.0',
            description=(
                'MuJoCo real time factor (1.0=실시간, 값이 작을수록 빠르게 진행). '
                'headless 배치 실행에서 시뮬레이션 속도를 조절할 때 사용합니다.'
            )
        ),
        OpaqueFunction(function=create_nodes)
    ])
