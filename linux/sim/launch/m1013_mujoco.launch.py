"""M1013 + 2F-85 + 손목 D435 MuJoCo 시뮬레이션 (가상 모드, 두산 에뮬레이터 연동).

두산 dsr_bringup2_mujoco.launch.py 와 dsr_mujoco.launch.py 를 합친 것이다. 차이는
로봇 MJCF를 sim/model_builder.py 로 만든다는 점(그리퍼 + link_5의 D435 카메라)과
씬 기본값이 sim/scenes/table_cubes.xml 이라는 점뿐이다 (scene:=frames 면 table_frames.xml).

예전 방식이다. 지금은 m1013_drfl.launch.py 를 쓰고, 이 파일은 두산 ROS2 제어기가 필요한 스킬 프로그램
(robot/, examples/)을 돌릴 때만 쓴다. 그 프로그램들이 큐브 장면의 고정 좌표를 쓰므로 여기 기본값은 큐브 장면이다.

동작 경로: DSR_ROBOT2(movej/movel) → 에뮬레이터(Docker) → dsr_controller2 →
/dsr01/joint_states → mujoco_bridge → MuJoCo 위치 제어기.  그리퍼는
/dsr01/mj/left_knuckle_position_controller/commands 로 직접 제어한다.

사용:
  source ~/ros2_ws/install/setup.bash
  ros2 launch sim/launch/m1013_mujoco.launch.py            # RViz 포함
  ros2 launch sim/launch/m1013_mujoco.launch.py gui:=false headless:=false
  ros2 launch sim/launch/m1013_mujoco.launch.py scene:=frames   # 틀 장면
"""
import shutil
import sys
import tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

SIM_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM_DIR))
from model_builder import build_robot_xml, build_scene_xml  # noqa: E402

from dsr_bringup2.utils import read_update_rate, show_git_info  # noqa: E402

ARGUMENTS = [
    DeclareLaunchArgument('name', default_value='dsr01', description='NAME_SPACE'),
    DeclareLaunchArgument('host', default_value='127.0.0.1', description='ROBOT_IP'),
    DeclareLaunchArgument('port', default_value='12345', description='ROBOT_PORT'),
    DeclareLaunchArgument('mode', default_value='virtual', description='OPERATION MODE'),
    DeclareLaunchArgument('model', default_value='m1013', description='ROBOT_MODEL'),
    DeclareLaunchArgument('color', default_value='white', description='ROBOT_COLOR'),
    DeclareLaunchArgument('gui', default_value='true', description='Start RViz2'),
    DeclareLaunchArgument('gripper', default_value='2f85', description='Gripper (2f85 / none)'),
    DeclareLaunchArgument('scene', default_value='cubes', choices=['cubes', 'frames'],
                          description='Scene: cubes and holes / frames with markers'),
    DeclareLaunchArgument('scene_path', default_value='',
                          description='Scene template XML to use instead of scene (robot is included automatically)'),
    DeclareLaunchArgument('headless', default_value='false', description='Run MuJoCo without viewer'),
    DeclareLaunchArgument('rt_host', default_value='', description='ROBOT_RT_IP'),
    DeclareLaunchArgument('tf_prefix', default_value='', description='TF prefix'),
]


def prepare_mjcf(context, *args, **kwargs):
    models_dir = Path(get_package_share_directory('dsr_description2')) / 'mujoco_models'
    model = context.launch_configurations['model']
    gripper = context.launch_configurations['gripper']
    scene_path = context.launch_configurations['scene_path']
    if not scene_path:
        scene_path = SIM_DIR / 'scenes' / f"table_{context.launch_configurations['scene']}.xml"
    scene_template = Path(scene_path).expanduser().resolve()
    if not scene_template.exists():
        raise FileNotFoundError(f"scene template not found: {scene_template}")

    out_dir = Path(tempfile.mkdtemp(prefix=f"llm2robot_{model}_"))
    robot_xml = build_robot_xml(models_dir, out_dir, model=model, gripper=gripper)
    scene_xml = build_scene_xml(scene_template, robot_xml, models_dir, out_dir)

    mujoco_share = Path(get_package_share_directory('dsr_mujoco')) / 'config'
    if gripper.lower() != 'none':
        controller_yaml = mujoco_share / f"dsr_mujoco_controller_with_{gripper}.yaml"
    else:
        controller_yaml = mujoco_share / "dsr_mujoco_controller.yaml"

    # 관절 PID 파일의 경로가 두산 xacro 안에 정해져 있어, 만든 URDF 에서 이 저장소의 것으로 바꾼다
    description = get_package_share_directory('dsr_description2')
    urdf = xacro.process_file(f"{description}/xacro/{model}.urdf.xacro", mappings={
        'use_mujoco': 'true', 'color': context.launch_configurations['color'],
        'namespace': context.launch_configurations['name'] + '/mj', 'gripper': gripper,
        'mujoco_model': str(scene_xml), 'headless': context.launch_configurations['headless'],
    }).toxml()
    if model == 'm1013':
        doosan_pids = f"{description}/mujoco_models/{model}/pids.yaml"
        if doosan_pids not in urdf:
            raise RuntimeError(f"pids_config_file not found in URDF: {doosan_pids}")
        urdf = urdf.replace(doosan_pids, str(SIM_DIR / 'config' / 'pids.yaml'))

    return [
        SetLaunchConfiguration('mj_urdf', urdf),
        SetLaunchConfiguration('controller_param_file', str(controller_yaml)),
        LogInfo(msg=f"[llm2robot] MuJoCo scene: {scene_xml}"),
        RegisterEventHandler(OnShutdown(
            on_shutdown=lambda event, ctx: shutil.rmtree(out_dir, ignore_errors=True))),
    ]


def generate_launch_description():
    name = LaunchConfiguration('name')
    mj_ns = PathJoinSubstitution([name, 'mj'])
    update_rate = str(read_update_rate())
    show_git_info()

    xacro_file = PathJoinSubstitution(
        [FindPackageShare('dsr_description2'), 'xacro', LaunchConfiguration('model')])

    # --- 두산 제어기 쪽 (에뮬레이터와 통신) ---
    robot_description = {"robot_description": ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ', xacro_file, '.urdf.xacro',
        ' color:=', LaunchConfiguration('color'),
        ' name:=', name,
        ' host:=', LaunchConfiguration('host'),
        ' rt_host:=', LaunchConfiguration('rt_host'),
        ' port:=', LaunchConfiguration('port'),
        ' mode:=', LaunchConfiguration('mode'),
        ' model:=', LaunchConfiguration('model'),
        ' update_rate:=', update_rate,
    ]), value_type=str)}

    robot_controllers = PathJoinSubstitution(
        [FindPackageShare('dsr_controller2'), 'config', 'dsr_controller2.yaml'])
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('dsr_description2'), 'rviz', 'default.rviz'])

    run_emulator = Node(
        package='dsr_bringup2', executable='run_emulator', namespace=name,
        parameters=[{"name": name}, {"rate": 100}, {"standby": 5000}, {"command": True},
                    {"host": LaunchConfiguration('host')}, {"port": LaunchConfiguration('port')},
                    {"mode": LaunchConfiguration('mode')}, {"model": LaunchConfiguration('model')},
                    {"gripper": "none"}, {"mobile": "none"},
                    {"rt_host": LaunchConfiguration('rt_host')}],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'virtual'"])),
        output='screen',
    )
    mujoco_bridge = Node(
        package='dsr_bringup2', executable='mujoco_bridge', namespace=name,
        parameters=[{"model": LaunchConfiguration('model')}], output='log',
    )
    control_node = Node(
        package='controller_manager', executable='ros2_control_node', namespace=name,
        parameters=[robot_description, robot_controllers], output='screen',
    )
    robot_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', namespace=name, output='both',
        parameters=[{'frame_prefix': LaunchConfiguration('tf_prefix')}, robot_description,
                    {"use_sim_time": True}],
    )
    rviz = Node(
        package='rviz2', executable='rviz2', namespace=name, name='rviz2', output='log',
        arguments=['-d', rviz_config], condition=IfCondition(LaunchConfiguration('gui')),
        parameters=[{"use_sim_time": True}],
    )
    jsb_spawner = Node(
        package='controller_manager', executable='spawner', namespace=name,
        arguments=['joint_state_broadcaster', '-c', 'controller_manager'],
    )
    dsr_spawner = Node(
        package='controller_manager', executable='spawner', namespace=name,
        arguments=['dsr_controller2', '-c', 'controller_manager'],
    )

    # --- MuJoCo 쪽 ---
    mj_description = {"robot_description": ParameterValue(LaunchConfiguration('mj_urdf'), value_type=str)}

    mj_state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=mj_ns,
        output='log', parameters=[mj_description, {"use_sim_time": True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )
    mujoco_node = Node(
        package='mujoco_ros2_control', executable='ros2_control_node', namespace=mj_ns,
        output='screen',
        parameters=[LaunchConfiguration('controller_param_file'),
                    str(SIM_DIR / 'config' / 'mujoco_camera.yaml'),
                    {"use_sim_time": True}],
    )
    mj_jsb_spawner = Node(
        package='controller_manager', executable='spawner', namespace=mj_ns,
        arguments=['joint_state_broadcaster', '-c', 'controller_manager'], output='screen',
    )
    mj_pos_spawner = Node(
        package='controller_manager', executable='spawner', namespace=mj_ns,
        arguments=['dsr_position_controller', '-c', 'controller_manager'], output='screen',
    )
    mj_gripper_spawner = Node(
        package='controller_manager', executable='spawner', namespace=mj_ns,
        arguments=['left_knuckle_position_controller', '-c', 'controller_manager'], output='screen',
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('gripper'), "' == '2f85'"])),
    )

    start_mujoco_after_dsr = RegisterEventHandler(OnProcessExit(
        target_action=dsr_spawner,
        on_exit=[mj_state_pub, mujoco_node],
    ))
    spawn_mj_controllers = RegisterEventHandler(OnProcessStart(
        target_action=mujoco_node,
        on_start=[TimerAction(period=0.2, actions=[mj_jsb_spawner, mj_pos_spawner, mj_gripper_spawner])],
    ))
    rviz_after_dsr = RegisterEventHandler(OnProcessExit(target_action=dsr_spawner, on_exit=[rviz]))

    return LaunchDescription(ARGUMENTS + [
        OpaqueFunction(function=prepare_mjcf),
        run_emulator,
        robot_state_pub,
        dsr_spawner,
        jsb_spawner,
        rviz_after_dsr,
        control_node,
        start_mujoco_after_dsr,
        spawn_mj_controllers,
        mujoco_bridge,
    ])
