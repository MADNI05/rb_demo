import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory("rb_demo")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    urdf_path = os.path.join(pkg_share, "urdf", "robot.urdf")
    robot_desc = xacro.process_file(urdf_path).toxml()

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc}],
    )

    world_path = os.path.join(pkg_share, "worlds", "ascendant_terrain.sdf")
    gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.join(pkg_share, "worlds"),
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

    spawn_robot_node = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "robot_description",
            "-name", "rb_demo",
            "-z", "0.12",
        ],
    )

    spawn_robot = TimerAction(
        period=2.0,
        actions=[spawn_robot_node],
    )

    wheel_joints = [
        "left_rear_wheel_joint",
        "left_mid_wheel_joint",
        "left_front_wheel_joint",
        "right_rear_wheel_joint",
        "right_mid_wheel_joint",
        "right_front_wheel_joint",
    ]

    bridge_args = [
        "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
        "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
    ]
    for joint in wheel_joints:
        bridge_args.append(
            f"/model/rb_demo/joint/{joint}/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double"
        )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=bridge_args,
    )

    cmd_vel_bridge = Node(
        package="rb_demo",
        executable="cmd_vel_to_wheels.py",
        output="screen",
    )

    return LaunchDescription([
        gz_resource_path,
        rsp,
        gz_sim,
        spawn_robot,
        bridge,
        cmd_vel_bridge,
    ])
