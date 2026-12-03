import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    description_dir = get_package_share_directory("inmoov_description")
    perception_dir = get_package_share_directory("inmoov_perception")
    s2s_bridge_dir = get_package_share_directory("s2s_bridge")

    server_url_arg = DeclareLaunchArgument(
        "server_url",
        default_value="ws://10.0.0.202:8765/v1/realtime",
        description="WebSocket URL for the realtime S2S server",
    )
    ollama_url_arg = DeclareLaunchArgument(
        "ollama_url",
        default_value="http://10.0.0.202:11434/v1/chat/completions",
        description="OpenAI-compatible Ollama chat completions URL",
    )
    vlm_model_arg = DeclareLaunchArgument(
        "vlm_model",
        default_value="qwen3-vl:8b-instruct",
        description="Ollama VLM model name",
    )
    yolo_onnx_path_arg = DeclareLaunchArgument(
        "yolo_onnx_path",
        default_value="",
        description="Optional path to YOLO .onnx model for OpenCV DNN head tracking",
    )

    display_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_dir, "launch", "display.launch.py")
        )
    )

    perception_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(perception_dir, "launch", "perception.launch.py")
        ),
        launch_arguments={
            "ollama_url": LaunchConfiguration("ollama_url"),
            "vlm_model": LaunchConfiguration("vlm_model"),
            "yolo_onnx_path": LaunchConfiguration("yolo_onnx_path"),
        }.items(),
    )

    s2s_bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(s2s_bridge_dir, "launch", "s2s_bridge.launch.py")
        ),
        launch_arguments={
            "server_url": LaunchConfiguration("server_url"),
        }.items(),
    )

    # Start display + perception first so motion_manager, camera, and VLM
    # subscribers are ready before the S2S WebSocket bridge accepts clients.
    delayed_s2s_bridge = TimerAction(
        period=2.0,
        actions=[s2s_bridge_launch],
    )

    return LaunchDescription(
        [
            server_url_arg,
            ollama_url_arg,
            vlm_model_arg,
            yolo_onnx_path_arg,
            display_launch,
            perception_launch,
            delayed_s2s_bridge,
        ]
    )
