from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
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
    target_class_arg = DeclareLaunchArgument(
        "target_class",
        default_value="person",
        description="Initial COCO class for YOLO head tracking",
    )
    yolo_onnx_path_arg = DeclareLaunchArgument(
        "yolo_onnx_path",
        default_value="",
        description="Optional path to YOLO .onnx model for OpenCV DNN head tracking",
    )

    camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="camera_node",
        output="screen",
        parameters=[
            {"video_device": "/dev/video0"},
            {"pixel_format": "YUYV"},
            {"image_size": [640, 480]},
            {"time_per_frame": [1, 30]},
        ],
        remappings=[("image_raw", "/camera/image_raw")],
    )

    perception_node = Node(
        package="inmoov_perception",
        executable="inmoov_perception_node",
        name="inmoov_perception_node",
        output="screen",
        parameters=[
            {
                "ollama_url": LaunchConfiguration("ollama_url"),
                "vlm_model": LaunchConfiguration("vlm_model"),
                "target_class": LaunchConfiguration("target_class"),
                "yolo_onnx_path": LaunchConfiguration("yolo_onnx_path"),
            }
        ],
    )

    return LaunchDescription(
        [
            ollama_url_arg,
            vlm_model_arg,
            target_class_arg,
            yolo_onnx_path_arg,
            camera_node,
            perception_node,
        ]
    )
