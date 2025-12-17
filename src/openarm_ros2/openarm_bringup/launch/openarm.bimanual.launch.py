# Copyright 2025 Enactic, Inc.
# Copyright 2024 Stogl Robotics Consulting UG (haftungsbeschränkt)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0 
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# ==========================================
# 1. 依赖导入
# ==========================================
import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
    OpaqueFunction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# ==========================================
# 2. 工具函数：根据 arm_prefix 生成命名空间
#    返回 None 或干净的 namespace 字符串（去掉首尾 /）
# ==========================================
def namespace_from_context(context: LaunchContext, arm_prefix):
    arm_prefix_str = context.perform_substitution(arm_prefix)
    if arm_prefix_str:
        return arm_prefix_str.strip('/')
    return None


# ==========================================
# 3. 工具函数：把 xacro 渲染成 URDF 字符串
#    所有“替换符”都要先通过 context.perform_substitution 变成真字符串
# ==========================================
def generate_robot_description(
    context: LaunchContext,
    description_package,
    description_file,
    arm_type,
    use_fake_hardware,
    right_can_interface,
    left_can_interface,
):
    """根据上下文实参，解析 xacro 并返回 robot_description 字符串"""

    # 把 LaunchConfiguration 对象“翻译”成真正的字符串
    description_package_str = context.perform_substitution(description_package)
    description_file_str = context.perform_substitution(description_file)
    arm_type_str = context.perform_substitution(arm_type)
    use_fake_hardware_str = context.perform_substitution(use_fake_hardware)
    right_can_interface_str = context.perform_substitution(right_can_interface)
    left_can_interface_str = context.perform_substitution(left_can_interface)

    # 拼接 xacro 绝对路径
    xacro_path = os.path.join(
        get_package_share_directory(description_package_str),
        "urdf", "robot", description_file_str
    )

    # 调用 xacro 并传入 mappings（即 <xacro:arg> 的值）
    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": arm_type_str,
            "bimanual": "true",                # 固定双臂
            "use_fake_hardware": use_fake_hardware_str,
            "ros2_control": "true",            # 必须启用 ros2_control
            "right_can_interface": right_can_interface_str,
            "left_can_interface": left_can_interface_str,
        }
    ).toprettyxml(indent="  ")

    return robot_description


# ==========================================
# 4. 工具函数：生成 robot_state_publisher 与 ros2_control_node
#    如果指定了 arm_prefix，会把两个节点都放进对应 namespace
# ==========================================
def robot_nodes_spawner(
    context: LaunchContext,
    description_package,
    description_file,
    arm_type,
    use_fake_hardware,
    controllers_file,
    right_can_interface,
    left_can_interface,
    arm_prefix,
):
    """生成底层两个核心节点，并可选加命名空间"""

    # 步骤1：计算命名空间（可选，由arm_prefix决定）
    namespace = namespace_from_context(context, arm_prefix)

    # 步骤2：生成URDF字符串（解析xacro，传入硬件/接口参数）
    robot_description = generate_robot_description(
        context, description_package, description_file, arm_type,
        use_fake_hardware, right_can_interface, left_can_interface,
    )

    # 步骤3：处理控制器配置文件路径（命名空间适配）
    controllers_file_str = context.perform_substitution(controllers_file)

    # 如果带 namespace，自动切换成“带命名空间”的控制器 yaml
    if namespace:
        controllers_file_str = controllers_file_str.replace(
            "openarm_v10_bimanual_controllers.yaml",
            "openarm_v10_bimanual_controllers_namespaced.yaml"
        )

    robot_description_param = {"robot_description": robot_description}

    # 步骤4：创建robot_state_publisher节点
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        namespace=namespace,                      # 可能为 None
        parameters=[robot_description_param],
    )

    # 步骤5：创建ros2_control_node（controller_manager）
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        namespace=namespace,
        parameters=[robot_description_param, controllers_file_str],
    )

    # 步骤6：返回要启动的节点列表
    return [robot_state_pub_node, control_node]


# ==========================================
# 5. 工具函数：根据所选控制器名字生成对应的 spawner
#    支持 forward_position_controller / joint_trajectory_controller
# ==========================================
def controller_spawner(
    context: LaunchContext,
    robot_controller,
    arm_prefix,
):
    """生成主臂控制器 spawner（左右各一个）"""

    namespace = namespace_from_context(context, arm_prefix)
    # 拼 controller_manager 的 service 前缀
    controller_manager_ref = f"/{namespace}/controller_manager" if namespace else "/controller_manager"

    robot_controller_str = context.perform_substitution(robot_controller)

    if robot_controller_str == "forward_position_controller":
        left = "left_forward_position_controller"
        right = "right_forward_position_controller"
    elif robot_controller_str == "joint_trajectory_controller":
        left = "left_joint_trajectory_controller"
        right = "right_joint_trajectory_controller"
    else:
        raise ValueError(f"Unknown robot_controller: {robot_controller_str}")

    # 一次性拉起左右臂两个控制器
    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        arguments=[left, right, "-c", controller_manager_ref],
    )

    return [robot_controller_spawner]


# ==========================================
# 6. 主入口：generate_launch_description
# ==========================================
def generate_launch_description():
    """生成 OpenArm 双臂 launch 描述"""

    # 6.1 声明所有 launch 参数（可在命令行或上层 launch 覆盖）
    declared_arguments = [
        DeclareLaunchArgument(
            "description_package",
            default_value="openarm_description",
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="v10.urdf.xacro",
            description="URDF/XACRO description file with the robot.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value="v10",
            description="Type of arm (e.g., v10).",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Use fake hardware instead of real hardware.",
        ),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller",
                     "joint_trajectory_controller"],
            description="Robot controller to start.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="openarm_bringup",
            description="Package with the controller's configuration in config folder.",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value="",
            description="Prefix for the arm for topic namespacing.",
        ),
        DeclareLaunchArgument(
            "right_can_interface",
            default_value="can0",
            description="CAN interface to use for the right arm.",
        ),
        DeclareLaunchArgument(
            "left_can_interface",
            default_value="can1",
            description="CAN interface to use for the left arm.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_v10_bimanual_controllers.yaml",
            description="Controllers file(s) to use. Can be a single file or comma-separated list of files.",
        ),
    ]

    # 6.2 把参数转成 LaunchConfiguration 对象，方便后续传参
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    arm_type = LaunchConfiguration("arm_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_controller = LaunchConfiguration("robot_controller")
    runtime_config_package = LaunchConfiguration("runtime_config_package")
    controllers_file = LaunchConfiguration("controllers_file")
    rightcan_interface = LaunchConfiguration("right_can_interface")
    left_can_interface = LaunchConfiguration("left_can_interface")
    arm_prefix = LaunchConfiguration("arm_prefix")

    # 6.3 拼接控制器 yaml 完整路径（替换符形式，稍后解析）
    controllers_file = PathJoinSubstitution(
        [FindPackageShare(runtime_config_package),
         "config", "v10_controllers", controllers_file]
    )

    # 6.4 延迟生成 robot 底层节点（robot_state_publisher + ros2_control_node）
    robot_nodes_spawner_func = OpaqueFunction(
        function=robot_nodes_spawner,
        args=[description_package, description_file, arm_type,
              use_fake_hardware, controllers_file, rightcan_interface,
              left_can_interface, arm_prefix]
    )

    # 6.5 RViz 配置文件路径（替换符形式）
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare(description_package), "rviz", "bimanual.rviz"]
    )

    # 6.6 RViz 节点
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
    )

    # 6.7 关节状态广播器 spawner（延迟，带 namespace 支持）
    joint_state_broadcaster_spawner = OpaqueFunction(
        function=lambda context: [Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace_from_context(context, arm_prefix),
            arguments=["joint_state_broadcaster",
                       "--controller-manager",
                       f"/{namespace_from_context(context, arm_prefix)}/controller_manager"
                       if namespace_from_context(context, arm_prefix)
                       else "/controller_manager"],
        )]
    )

    # 6.8 主臂控制器 spawner（延迟，带 namespace 支持）
    controller_spawner_func = OpaqueFunction(
        function=controller_spawner,
        args=[robot_controller, arm_prefix]
    )

    # 6.9 夹爪控制器 spawner（延迟，带 namespace 支持）
    gripper_controller_spawner = OpaqueFunction(
        function=lambda context: [Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace_from_context(context, arm_prefix),
            arguments=["left_gripper_controller",
                       "right_gripper_controller", "-c",
                       f"/{namespace_from_context(context, arm_prefix)}/controller_manager"
                       if namespace_from_context(context, arm_prefix)
                       else "/controller_manager"],
        )]
    )

    # 6.10 给各 spawner 加延时，避免 controller_manager 还没启动完成就 spawner 失败
    LAUNCH_DELAY_SECONDS = 1.0
    delayed_joint_state_broadcaster = TimerAction(
        period=LAUNCH_DELAY_SECONDS,
        actions=[joint_state_broadcaster_spawner],
    )
    delayed_robot_controller = TimerAction(
        period=LAUNCH_DELAY_SECONDS,
        actions=[controller_spawner_func],
    )
    delayed_gripper_controller = TimerAction(
        period=LAUNCH_DELAY_SECONDS,
        actions=[gripper_controller_spawner],
    )

    # 6.11 最终 launch 描述：先声明参数，再启动节点/延迟器
    return LaunchDescription(
        declared_arguments + [
            robot_nodes_spawner_func,          # 底层两个节点
            rviz_node,                         # RViz
        ] +
        [
            delayed_joint_state_broadcaster,   # 1 秒后开始 JSB
            delayed_robot_controller,          # 1 秒后开始主臂控制器
            delayed_gripper_controller,        # 1 秒后开始夹爪控制器
        ]
    )