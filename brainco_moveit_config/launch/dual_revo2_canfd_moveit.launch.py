#!/usr/bin/env python3
"""Run each CAN FD hand in its own control process and connect both to MoveIt."""

from pathlib import Path
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _value(context, name):
    return LaunchConfiguration(name).perform(context)


def _protocol_config(context, side, driver_share):
    override = _value(context, f"{side}_protocol_config_file")
    path = Path(override) if override else Path(f"protocol_canfd_{side}.yaml")
    if not path.is_absolute():
        path = driver_share / "config" / path
    with path.open() as stream:
        config = yaml.safe_load(stream)
    hardware = config["hardware"]
    if hardware.get("protocol") != "canfd":
        raise ValueError(f"{path}: this launch requires hardware.protocol: canfd")
    for key in ("can_card_index", "can_channel_index"):
        value = _value(context, f"{side}_{key}")
        if value:
            hardware[key] = int(value)
        if int(hardware[key]) < 0:
            raise ValueError(f"{side} {key} must be nonnegative")
    return config


def _endpoint(config):
    hardware = config["hardware"]
    return tuple(int(hardware[key]) for key in (
        "can_device_type", "can_card_index", "can_channel_index"))


def _write_yaml(path, config):
    with path.open("w") as stream:
        yaml.safe_dump(config, stream)
    return str(path)


def _launch_setup(context):
    driver_share = Path(get_package_share_directory("brainco_hand_driver"))
    moveit_share = Path(get_package_share_directory("brainco_moveit_config"))
    if_sim = _value(context, "if_sim") == "true"
    rate = int(_value(context, "update_rate"))
    if rate <= 0:
        raise ValueError("update_rate must be positive")
    protocols = {
        side: _protocol_config(context, side, driver_share)
        for side in ("left", "right")
    }
    endpoints = {side: _endpoint(config) for side, config in protocols.items()}
    if not if_sim and endpoints["left"] == endpoints["right"]:
        raise ValueError(
            "Both hands select the same CAN FD adapter and channel. Set the actual "
            "left/right can_card_index and can_channel_index via launch arguments "
            "or protocol YAML files before starting two control processes.")

    moveit_config = (
        MoveItConfigsBuilder("dual_revo2", package_name="brainco_moveit_config")
        .robot_description(
            file_path="config/dual_revo2.urdf.xacro",
            mappings={"use_real_hardware": "false"})
        .robot_description_semantic(file_path="config/dual_revo2.srdf")
        .trajectory_execution(file_path="config/dual_revo2_split_moveit_controllers.yaml")
        .joint_limits(file_path="config/dual_revo2_joint_limits.yaml")
        .robot_description_kinematics(file_path="config/dual_revo2_kinematics.yaml")
        .to_moveit_configs()
    )
    with (moveit_share / "config/dual_revo2_controllers.yaml").open() as stream:
        controller_template = yaml.safe_load(stream)

    temporary = tempfile.TemporaryDirectory(prefix="revo2-canfd-moveit-")
    temporary_path = Path(temporary.name)

    def cleanup(_context):
        temporary.cleanup()
        return []

    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        LogInfo(msg=f"Dual CAN FD: separate control processes; mock hardware={if_sim}"),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            parameters=[moveit_config.robot_description, {"use_sim_time": False}],
            output="screen"),
    ]
    if not if_sim and endpoints["left"][:2] == endpoints["right"][:2]:
        actions.append(LogInfo(msg=(
            "Both processes use different channels of the same CAN FD adapter. "
            "Cross-process adapter sharing depends on the vendor driver; "
            "separate adapters avoid sharing device open/close operations.")))

    moveit_parameters = [
        moveit_config.to_dict(),
        {"use_sim_time": False, "moveit_manage_controllers": False,
         "publish_robot_description_semantic": True,
         "allow_trajectory_execution": True,
         "publish_planning_scene": True,
         "publish_geometry_updates": True,
         "publish_state_updates": True,
         "publish_transforms_updates": True,
         "monitor_dynamics": False},
    ]
    moveit_nodes = [Node(
        package="moveit_ros_move_group", executable="move_group",
        parameters=moveit_parameters, output="screen")]
    if _value(context, "use_rviz") == "true":
        moveit_nodes.append(Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", str(moveit_share / "config/moveit.rviz")],
            parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
            output="log"))

    ready = set()

    def controllers_ready(side):
        def callback(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if event.returncode != 0:
                return [EmitEvent(event=Shutdown(reason=(
                    f"{side} controller setup failed (exit {event.returncode})")))]
            ready.add(side)
            return moveit_nodes if len(ready) == 2 else []
        return callback

    def manager_exited(side):
        def callback(event, launch_context):
            if launch_context.is_shutdown:
                return []
            return [EmitEvent(event=Shutdown(reason=(
                f"{side} control process exited (exit {event.returncode})")))]
        return callback

    for side in ("left", "right"):
        namespace = f"revo2_{side}"
        controller_name = f"{side}_revo2_hand_controller"
        manager_name = f"/{namespace}/controller_manager"
        protocol_path = _write_yaml(
            temporary_path / f"{side}_protocol.yaml", protocols[side])
        hand_description = xacro.process_file(
            str(driver_share / "urdf/revo2.single.system.xacro"),
            mappings={
                "hand_side": side,
                "protocol_config_file": protocol_path,
                "initial_positions_file": str(
                    driver_share / "config/revo2_initial_positions.yaml"),
                "read_touch_status": _value(context, "read_touch_status"),
                "if_sim": str(if_sim).lower(),
            }).toprettyxml(indent="  ")
        manager_parameters = controller_template["controller_manager"]["ros__parameters"]
        controller_parameters = {
            manager_name: {"ros__parameters": {
                "update_rate": rate,
                "joint_state_broadcaster": manager_parameters["joint_state_broadcaster"],
                controller_name: manager_parameters[controller_name],
            }},
            f"/{namespace}/joint_state_broadcaster": {"ros__parameters": {
                # Publish partial states on the shared /joint_states topic.
                # MoveIt and the single dual-hand RSP track joints by name.
                "use_local_topics": False,
            }},
            f"/{namespace}/{controller_name}": controller_template[controller_name],
        }
        controllers_path = _write_yaml(
            temporary_path / f"{side}_controllers.yaml", controller_parameters)
        manager = Node(
            package="controller_manager", executable="ros2_control_node",
            namespace=namespace,
            parameters=[{"robot_description": hand_description}, controllers_path],
            remappings=[("joint_states", "/joint_states")],
            output="screen")
        spawner = Node(
            package="controller_manager", executable="spawner",
            namespace=namespace,
            arguments=[
                "joint_state_broadcaster", controller_name,
                "-c", manager_name, "--param-file", controllers_path,
                "--controller-manager-timeout", "30",
            ], output="screen")
        actions.extend([
            LogInfo(msg=f"{side}: CAN FD (type, card, channel)={endpoints[side]}"),
            RegisterEventHandler(OnProcessExit(
                target_action=manager, on_exit=manager_exited(side))),
            RegisterEventHandler(OnProcessExit(
                target_action=spawner, on_exit=controllers_ready(side))),
            manager, spawner,
        ])
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("if_sim", default_value="false", choices=["true", "false"],
                              description="Use GenericSystem to test without CAN hardware."),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("update_rate", default_value="100"),
        DeclareLaunchArgument("read_touch_status", default_value="true",
                              choices=["true", "false"]),
    ]
    for side in ("left", "right"):
        arguments.extend([
            DeclareLaunchArgument(
                f"{side}_protocol_config_file", default_value="",
                description="CAN FD YAML path; relative paths use brainco_hand_driver/config."),
            DeclareLaunchArgument(
                f"{side}_can_card_index", default_value="",
                description="Override adapter index; empty uses protocol YAML."),
            DeclareLaunchArgument(
                f"{side}_can_channel_index", default_value="",
                description="Override channel index; empty uses protocol YAML."),
        ])
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
