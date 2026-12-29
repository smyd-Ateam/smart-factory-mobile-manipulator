"""YOLO 검출 노드 + 목표 3D 위치 노드 실행.

  ros2 launch mm_perception detector.launch.py model:=$HOME/yolo_models/synth_v7_640_openvino_model
  ros2 launch mm_perception detector.launch.py model:=... image_reliability:=reliable image_depth:=2
  ros2 launch mm_perception detector.launch.py ov_config:="INFERENCE_NUM_THREADS=4,SCHEDULING_CORE_TYPE=PCORE_ONLY"
  ros2 launch mm_perception detector.launch.py point_mode:=axis axis_z:=mid      # target_pose를 물체 중심축으로
  ros2 launch mm_perception detector.launch.py target_pose:=false               # 검출 노드만
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("model", default_value=os.path.expanduser("~/yolo_models/synth_v7_640_openvino_model")),
        DeclareLaunchArgument("device", default_value="cpu"),
        DeclareLaunchArgument("ov_precision", default_value="f32",
                              description="OpenVINO 추론 정밀도 (팀 기본 f32)"),
        DeclareLaunchArgument("ov_config", default_value="",
                              description='OpenVINO 추가 설정 "KEY=VAL,KEY2=VAL2" (예: INFERENCE_NUM_THREADS=4)'),
        DeclareLaunchArgument("imgsz", default_value="640"),
        DeclareLaunchArgument("conf", default_value="0.5"),
        DeclareLaunchArgument("save_dir", default_value=""),
        DeclareLaunchArgument("image_reliability", default_value="best_effort",
                              description="이미지 구독 QoS: best_effort 또는 reliable"),
        DeclareLaunchArgument("image_depth", default_value="5"),
        DeclareLaunchArgument("min_box_fill", default_value="0.10",
                              description="박스 안에서 배경과 다른 픽셀 비율이 이보다 작으면 버림 (0이면 끔)"),
        DeclareLaunchArgument("target_pose", default_value="true",
                              description="목표 3D 위치 노드(/perception/target_pose)도 같이 실행"),
        DeclareLaunchArgument("point_mode", default_value="surface",
                              description="target_pose 점: surface(깊이가 닿은 표면) / axis(물체 중심축)"),
        DeclareLaunchArgument("axis_z", default_value="mid",
                              description="point_mode:=axis일 때 z: bottom / mid / top / hit"),
        DeclareLaunchArgument("select", default_value="bearing",
                              description="같은 클래스 여러 개: bearing(정면에 가까운 것) / score"),
    ]
    target_pose = Node(
        package="mm_perception",
        executable="target_pose_node",
        parameters=[{
            "point_mode": LaunchConfiguration("point_mode"),
            "axis_z": LaunchConfiguration("axis_z"),
            "select": LaunchConfiguration("select"),
            "use_sim_time": True,
        }],
        condition=IfCondition(LaunchConfiguration("target_pose")),
        output="screen",
    )
    node = Node(
        package="mm_perception",
        executable="yolo_detector",
        parameters=[{
            "model": LaunchConfiguration("model"),
            "imgsz": LaunchConfiguration("imgsz"),
            "conf": LaunchConfiguration("conf"),
            "device": LaunchConfiguration("device"),
            "ov_precision": LaunchConfiguration("ov_precision"),
            "ov_config": LaunchConfiguration("ov_config"),
            "save_dir": LaunchConfiguration("save_dir"),
            "image_reliability": LaunchConfiguration("image_reliability"),
            "image_depth": LaunchConfiguration("image_depth"),
            "min_box_fill": LaunchConfiguration("min_box_fill"),
            "use_sim_time": True,
        }],
        output="screen",
    )
    return LaunchDescription(args + [node, target_pose])
