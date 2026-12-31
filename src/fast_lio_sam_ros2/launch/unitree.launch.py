import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, TimerAction
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    package = "fast_lio_sam_ros2"
    share = Path(get_package_share_directory(package))
    mode = arg("mode")
    bag = arg("bag_path")
    localization = mode == "localize"
    extend_map = arg("extend_map") == "true"
    playback = bool(bag)
    foxy = os.environ.get("ROS_DISTRO") == "foxy"
    use_sim_time = playback and not foxy
    if mode == "replay" and not playback:
        raise RuntimeError("The replay mode requires bag_path pointing to a rosbag2 recording.")
    if mode == "map" and playback:
        raise RuntimeError("Use replay or localize for rosbag2 playback.")
    if extend_map and not localization:
        raise RuntimeError("extend_map requires localize mode and a reference PCD.")

    waist_tf = arg("publish_waist_tf") == "true"
    waist_frame = arg("waist_frame")
    pose_frame = arg("pose_frame") or (waist_frame if waist_tf else "body")
    height = arg("head_to_waist")
    map_dir = arg("map_directory") or str(
        Path.home() / ("mid360_map_ros2_replay" if mode == "replay" else "mid360_map_ros2")
    )
    map_path = arg("map_path") or str(Path.home() / "mid360_map_ros2/filterGlobalMap.pcd")
    extension_map_path = arg("extension_map_path") or map_path
    input_odometry = "/fast_lio_sam/_odometry_raw" if extend_map else "/Odometry"
    mapping_parameters = {
        "use_sim_time": use_sim_time,
        "localization_only": localization,
        "common.live_input": not playback,
        "common.lid_topic": arg("lid_topic"),
        "common.imu_topic": arg("imu_topic"),
        "preprocess.scan_rate": int(arg("scan_rate")),
        "map_directory": str(Path(map_dir).expanduser().resolve()),
    }
    if localization:
        mapping_parameters.update({
            "publish.path_en": False,
            "publish.scan_bodyframe_pub_en": True,
            "globalMapPublishInterval": 0,
        })
    if extend_map:
        mapping_parameters["publish.scan_publish_en"] = True
    actions = []
    record_runner = os.environ.get("FASTLIO_RECORD_RUNNER")
    if record_runner:
        if playback or (mode != "map" and not extend_map):
            raise RuntimeError("record:=true requires live mapping or map extension.")
        bag_name = "extend_bag" if extend_map else "map_bag"
        topics = [arg("lid_topic"), arg("imu_topic"), "/Odometry"]
        if extend_map:
            topics.append("/localization/valid")
        actions.append(ExecuteProcess(
            cmd=[record_runner, "_record_live_bag", bag_name, *topics],
            name="fastlio_bag_record",
            output="screen",
            sigterm_timeout="60",
            on_exit=EmitEvent(event=Shutdown(reason="FAST-LIO bag recorder exited")),
        ))
    actions.append(Node(
        package=package,
        executable="fastlio_sam_mapping",
        # Foxy gives node-specific YAML settings precedence over wildcard settings.
        name="laser_mapping",
        namespace="",
        parameters=[arg("config"), mapping_parameters],
        remappings=[("/Odometry", input_odometry)] if extend_map else [],
        output="screen",
        on_exit=EmitEvent(event=Shutdown(reason="FAST-LIO mapping process exited")),
        sigterm_timeout="60",
    ))

    def static_transform(parent, child):
        roll = "3.141592653589793"
        if foxy:
            arguments = ["0", "0", height, "0", "0", roll, parent, child]
        else:
            arguments = ["--z", height, "--roll", roll, "--frame-id", parent, "--child-frame-id", child]
        return Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=arguments,
        )

    if waist_tf:
        actions.append(static_transform("body", waist_frame))
        if not localization:
            actions.append(static_transform("waist_init", "camera_init"))
    if localization:
        actions.append(Node(
            package=package,
            executable="fastlio_sam_localization",
            parameters=[{
                "use_sim_time": use_sim_time,
                "map_path": str(Path(map_path).expanduser().resolve()),
                "map_coordinates": arg("map_coordinates"),
                "map_head_to_waist": float(arg("map_head_to_waist")),
                "pose_frame": pose_frame,
                "registration_hz": float(arg("registration_hz")),
                "match_timeout": float(arg("match_timeout")),
                "extend_map": extend_map,
                "global_search_engine": arg("global_search_engine"),
                "extension_map_path": str(Path(extension_map_path).expanduser().resolve()),
                "input_odometry_topic": input_odometry,
            }],
            output="screen",
            on_exit=EmitEvent(event=Shutdown(reason="FAST-LIO localization process exited")),
            sigterm_timeout="60",
        ))
    if arg("rviz") == "true":
        config_name = "localization.rviz" if localization else "mapping.rviz"
        if extend_map:
            config_name = "extension.rviz"
        config = arg("rviz_config") or share / "rviz" / config_name
        fixed_frame = "map" if localization else ("waist_init" if waist_tf else "camera_init")
        actions.append(Node(
            package="rviz2", executable="rviz2",
            arguments=["-d", str(config), "-f", fixed_frame],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ))
    if playback:
        bag_path = Path(bag).expanduser().resolve()
        if not bag_path.exists():
            raise RuntimeError(f"Could not find rosbag2 recording: {bag_path}")
        command = ["ros2", "bag", "play", str(bag_path)]
        if not foxy:
            command += ["--clock", "--delay", "2.0"]
        command += ["--topics", arg("lid_topic"), arg("imu_topic")]
        player = ExecuteProcess(
            cmd=command,
            output="screen",
            on_exit=EmitEvent(event=Shutdown(reason="rosbag2 playback finished")),
        )
        actions.append(TimerAction(period=2.0, actions=[player]) if foxy else player)
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory("fast_lio_sam_ros2"))
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="localize", choices=["map", "localize", "replay"]),
        DeclareLaunchArgument("config", default_value=str(share / "config" / "mid360.yaml")),
        DeclareLaunchArgument("lid_topic", default_value="/utlidar/cloud_livox_mid360"),
        DeclareLaunchArgument("imu_topic", default_value="/utlidar/imu_livox_mid360"),
        DeclareLaunchArgument("scan_rate", default_value="10"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("rviz_config", default_value=""),
        DeclareLaunchArgument("bag_path", default_value=""),
        DeclareLaunchArgument("map_directory", default_value=""),
        DeclareLaunchArgument("map_path", default_value=""),
        DeclareLaunchArgument("extend_map", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("extension_map_path", default_value=""),
        DeclareLaunchArgument("global_search_engine", default_value="bbs2d", choices=["bbs2d", "bbs3d"]),
        DeclareLaunchArgument("map_coordinates", default_value="waist_init",
                              choices=["waist_init", "camera_init"]),
        DeclareLaunchArgument("map_head_to_waist", default_value="0.4"),
        DeclareLaunchArgument("publish_waist_tf", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("waist_frame", default_value="waist"),
        DeclareLaunchArgument("head_to_waist", default_value="0.4"),
        DeclareLaunchArgument("pose_frame", default_value=""),
        DeclareLaunchArgument("registration_hz", default_value="2.0"),
        DeclareLaunchArgument("match_timeout", default_value="3.0"),
        OpaqueFunction(function=launch_nodes),
    ])
