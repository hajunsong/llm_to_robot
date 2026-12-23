"""M1013 + 2F-85 + 손목 D435 MuJoCo 시뮬레이션. 두산 ROS2 제어기 없이 에뮬레이터와 MuJoCo 만 띄운다.

로봇 명령과 관절값은 실행기(motion_runner)가 DRFL 로 에뮬레이터에 직접 연결해 맡는다.

동작 경로: motion_runner → (DRFL) → 에뮬레이터(Docker)
           motion_runner → /dsr01/joint_states → mujoco_bridge → MuJoCo 위치 제어기
그리퍼는 /dsr01/mj/left_knuckle_position_controller/commands 로 직접 제어한다.

실행기가 떠 있지 않으면 /dsr01/joint_states 가 나오지 않아 MuJoCo 의 팔은 마지막 자세에 멈춰 있다.

사용:
  source ~/ros2_ws/install/setup.bash
  ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py                # 틀 장면 (기본값)
  ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py scene:=cubes   # 큐브 장면
  ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py emulator:=false   # 에뮬레이터는 건드리지 않고 MuJoCo 만
  ros2 launch ../robots/doosan_m1013/sim/sim_doosan.launch.py window:=1280x720+0+0   # 뷰어 창의 크기와 자리 (너비x높이+X+Y)

emulator:=false 는 에뮬레이터를 따로 띄워 두었을 때 쓴다 (같은 PC 든 다른 PC 든). 이때는 떠 있는
에뮬레이터 컨테이너를 지우거나 다시 띄우지 않는다. 실행기가 다른 PC 에 있으면 --drfl-host 로 에뮬레이터의
주소를 주고, /dsr01/joint_states 는 ROS2 로 건너온다. mujoco_bridge 는 MuJoCo 와 같은 PC 에서 돈다.

window 를 주지 않으면 뷰어 창은 지난 실행에서 마지막으로 놓았던 자리와 크기로 뜬다 (sim/window_placer.py 가
~/.config/llm_to_robot/mujoco_window.json 에 적어 둔다). X11 세션에서만 동작한다.
"""
import shutil
import sys
import tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart, OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(__file__).resolve().parent
SIM_DIR = HERE.parents[2] / 'linux' / 'sim'   # 로봇과 무관한 것: 장면, 모델 만들기, 카메라 설정
sys.path.insert(0, str(SIM_DIR))
from model_builder import build_robot_xml, build_scene_xml  # noqa: E402

ARGUMENTS = [
    DeclareLaunchArgument('name', default_value='dsr01', description='NAME_SPACE'),
    DeclareLaunchArgument('port', default_value='12345', description='EMULATOR_PORT'),
    DeclareLaunchArgument('model', default_value='m1013', description='ROBOT_MODEL'),
    DeclareLaunchArgument('color', default_value='white', description='ROBOT_COLOR'),
    DeclareLaunchArgument('gripper', default_value='2f85', description='Gripper (2f85 / none)'),
    DeclareLaunchArgument('scene', default_value='frames', choices=['frames', 'cubes'],
                          description='Scene: frames with markers / cubes and holes'),
    DeclareLaunchArgument('scene_path', default_value='',
                          description='Scene template XML to use instead of scene (robot is included automatically)'),
    DeclareLaunchArgument('headless', default_value='false', description='Run MuJoCo without viewer'),
    DeclareLaunchArgument('emulator', default_value='true', choices=['true', 'false'],
                          description='Start the emulator container. false: leave any running emulator untouched'),
    DeclareLaunchArgument('window', default_value='',
                          description='Viewer window as WIDTHxHEIGHT+X+Y. empty: restore the last run'),
]


def prepare_mjcf(context, *args, **kwargs):
    models_dir = Path(get_package_share_directory('dsr_description2')) / 'mujoco_models'
    model = context.launch_configurations['model']
    gripper = context.launch_configurations['gripper']
    scene_path = context.launch_configurations['scene_path']
    if not scene_path:
        scene_path = SIM_DIR / 'scenes' / f"table_{context.launch_configurations['scene']}.xml"  # 기본값은 틀 장면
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
        urdf = urdf.replace(doosan_pids, str(HERE / 'pids.yaml'))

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
    # 에뮬레이터 컨테이너만 띄운다. 로봇에 연결하지는 않는다
    run_emulator = Node(
        package='dsr_bringup2', executable='run_emulator', namespace=name,
        parameters=[{"name": name}, {"rate": 100}, {"standby": 5000}, {"command": True},
                    {"host": "127.0.0.1"}, {"port": LaunchConfiguration('port')},
                    {"mode": "virtual"}, {"model": LaunchConfiguration('model')},
                    {"gripper": "none"}, {"mobile": "none"}, {"rt_host": ""}],
        output='screen',
        condition=IfCondition(LaunchConfiguration('emulator')),
    )
    mujoco_bridge = Node(
        package='dsr_bringup2', executable='mujoco_bridge', namespace=name,
        parameters=[{"model": LaunchConfiguration('model')}], output='log',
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
    # 뷰어에는 창의 자리와 크기를 정하는 옵션이 없어, 창이 뜨면 밖에서 옮긴다
    window_placer = ExecuteProcess(
        cmd=[sys.executable, str(SIM_DIR / 'window_placer.py'), ['--window=', LaunchConfiguration('window')]],
        output='screen', condition=UnlessCondition(LaunchConfiguration('headless')),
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

    spawn_mj_controllers = RegisterEventHandler(OnProcessStart(
        target_action=mujoco_node,
        on_start=[TimerAction(period=0.2, actions=[mj_jsb_spawner, mj_pos_spawner, mj_gripper_spawner])],
    ))
    return LaunchDescription(ARGUMENTS + [
        OpaqueFunction(function=prepare_mjcf),
        run_emulator,
        mj_state_pub,
        window_placer,
        mujoco_node,
        spawn_mj_controllers,
        mujoco_bridge,
    ])
