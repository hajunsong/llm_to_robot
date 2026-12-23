"""로봇 묶음(robots/<이름>/)의 팔 + 2F-85 + 손목 D435 를 MuJoCo 에 띄운다 (docs/05 의 2단계).

모델, ros2_control 설정, 제어기 설정은 묶음의 값에서 만들어 낸다 (sim/robot_model.py). 제조사의 가상 제어기는
띄우지 않는다. 따로 띄워 두고, 실행기(motion_runner)가 그 관절값을 /<ns>/joint_states 로 내면
follow_joints.py 가 MuJoCo 의 팔에 넘긴다.

동작 경로: motion_runner → (제조사 SDK) → 가상 제어기
           motion_runner → /<ns>/joint_states → follow_joints → /<ns>/mj/arm_position_controller/commands
그리퍼는 /<ns>/mj/left_knuckle_position_controller/commands 로 직접 제어한다.
이름공간 <ns> 는 robot.yaml 의 ns 이다. 카메라 토픽과 /clock 에는 이름공간이 없다.

사용:
  source ~/ros2_ws/install/setup.bash
  ros2 launch ../robots/fairino_fr3/sim/sim_fairino.launch.py              # 틀 장면 (robot.yaml 에 scene 이 있으면 기본값)
  ros2 launch ../robots/fairino_fr3/sim/sim_fairino.launch.py scene:=empty # 빈 장면
  ros2 launch ../robots/fairino_fr3/sim/sim_fairino.launch.py headless:=true
  ros2 launch ../robots/fairino_fr3/sim/sim_fairino.launch.py window:=1280x720+0+0

두산 M1013 의 런치는 robots/doosan_m1013/sim/sim_doosan.launch.py 다.
"""
import shutil
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessStart, OnShutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = Path(__file__).resolve().parent
SIM_DIR = HERE.parents[2] / 'linux' / 'sim'   # 로봇과 무관한 것: 장면, 모델 만들기, 카메라 설정
sys.path.insert(0, str(SIM_DIR))
from model_builder import build_scene_xml  # noqa: E402
from robot_model import (ARM_CONTROLLER, GRIPPER_CONTROLLER, build_control_urdf, build_controller_yaml,  # noqa: E402
                         build_frames_scene, build_robot_xml, load_bundle)

ARGUMENTS = [
    DeclareLaunchArgument('robot', default_value=HERE.parent.name,
                          description='Robot bundle: a name under robots/ or a path to a bundle. default: this one'),
    DeclareLaunchArgument('gripper', default_value='2f85', description='Gripper (2f85 / none)'),
    DeclareLaunchArgument('scene', default_value='', choices=['', 'frames', 'empty'],
                          description='frames: table and frames from the scene values of robot.yaml / empty. '
                                      'default: frames if robot.yaml has scene'),
    DeclareLaunchArgument('scene_path', default_value='',
                          description='Scene template XML to use instead of scene (robot is included automatically)'),
    DeclareLaunchArgument('headless', default_value='false', description='Run MuJoCo without viewer'),
    DeclareLaunchArgument('window', default_value='',
                          description='Viewer window as WIDTHxHEIGHT+X+Y. empty: restore the last run'),
]


def launch_setup(context, *args, **kwargs):
    config = context.launch_configurations
    bundle = load_bundle(config['robot'])
    gripper = config['gripper']
    headless = config['headless'].lower() == 'true'

    # 2F-85 의 MJCF 는 지금 두산 패키지에 든 것을 쓴다 (장면의 meshdir 도 그쪽을 가리킨다)
    gripper_models = Path(get_package_share_directory('dsr_description2')) / 'mujoco_models'
    out_dir = Path(tempfile.mkdtemp(prefix=f"llm2robot_{bundle['name']}_"))
    robot_xml = build_robot_xml(bundle, gripper_models, out_dir, gripper=gripper)
    scene = config['scene'] or ('frames' if 'scene' in bundle else 'empty')
    if config['scene_path'] or scene == 'empty':
        scene_template = Path(config['scene_path'] or SIM_DIR / 'scenes' / 'empty.xml').expanduser().resolve()
        if not scene_template.exists():
            raise FileNotFoundError(f"scene template not found: {scene_template}")
        scene_xml = build_scene_xml(scene_template, robot_xml, gripper_models, out_dir)
    else:
        scene_xml = build_frames_scene(bundle, robot_xml, gripper_models, out_dir)
    urdf = build_control_urdf(bundle, scene_xml, headless, gripper=gripper)
    controller_yaml = build_controller_yaml(bundle, out_dir, gripper=gripper)

    ns = bundle['ns']
    mj_ns = f"{ns}/mj"
    state_pub = Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=mj_ns,
        output='log', parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}, {"use_sim_time": True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )
    mujoco_node = Node(
        package='mujoco_ros2_control', executable='ros2_control_node', namespace=mj_ns,
        output='screen',
        parameters=[str(controller_yaml), str(SIM_DIR / 'config' / 'mujoco_camera.yaml'), {"use_sim_time": True}],
    )
    controllers = ['joint_state_broadcaster', ARM_CONTROLLER]
    if gripper.lower() != 'none':
        controllers.append(GRIPPER_CONTROLLER)
    spawners = [Node(package='controller_manager', executable='spawner', namespace=mj_ns,
                     arguments=[name, '-c', 'controller_manager'], output='screen') for name in controllers]
    follow = ExecuteProcess(
        cmd=[sys.executable, str(SIM_DIR / 'follow_joints.py'), '--ns', ns, '--joints', *bundle['joints']],
        output='screen',
    )
    actions = [
        LogInfo(msg=f"[llm2robot] MuJoCo scene: {scene_xml}"),
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, ctx: shutil.rmtree(out_dir, ignore_errors=True))),
        state_pub,
        mujoco_node,
        RegisterEventHandler(OnProcessStart(target_action=mujoco_node,
                                            on_start=[TimerAction(period=0.2, actions=spawners)])),
        follow,
    ]
    if not headless:
        # 뷰어에는 창의 자리와 크기를 정하는 옵션이 없어, 창이 뜨면 밖에서 옮긴다
        actions.append(ExecuteProcess(
            cmd=[sys.executable, str(SIM_DIR / 'window_placer.py'), f"--window={config['window']}"],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
