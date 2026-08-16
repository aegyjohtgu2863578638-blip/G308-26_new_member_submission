#!/usr/bin/env python3
"""
一键启动文件：启动识别管线和结果订阅节点。

启动的组件：
    1. recognizer_node    — 核心识别管线（取流→定位→OCR→计算→发布）
    2. result_subscriber  — 结果订阅（接收并打印原始表达式和计算结果）

ROS2 话题通信链路：
    recognizer_node  ──/calculation_result (CalculationResult)──→  result_subscriber

设备 A（显示数学题）由用户自行准备，要求：
    - 白底黑字，Times New Roman 或类似衬线字体
    - 字号足够大（≥72px），适合远距离拍摄
    - 显示四则运算表达式（如 "12×4-132÷3"）

可配置参数（通过 launch 参数传递，命令行 := 覆盖）：

    摄像头参数：
        camera_device              — 摄像头设备编号（默认 0）
        camera_width               — 摄像头采集宽度（默认 1280）
        camera_height              — 摄像头采集高度（默认 720）

    识别参数：
        capture_interval           — 抓帧处理间隔，秒（默认 0.5）
        ocr_confidence_threshold   — OCR 置信度阈值 0.0~1.0（默认 0.3）
        best_of_window             — 累积多少次取置信度最高的发布（默认 10）

使用示例：
    # 一键启动
    ros2 launch math_quiz math_quiz.launch.py

    # 自定义摄像头
    ros2 launch math_quiz math_quiz.launch.py camera_device:=1 camera_width:=1920 camera_height:=1080
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成 Launch 描述：声明参数并配置识别管线和订阅节点。"""

    # ================================================================
    # 声明 Launch 参数
    # ================================================================

    args = [
        DeclareLaunchArgument('camera_device', default_value='0',
                              description='摄像头设备编号（0=内置, 1=外接）'),
        DeclareLaunchArgument('camera_width', default_value='1280',
                              description='采集宽度（像素）'),
        DeclareLaunchArgument('camera_height', default_value='720',
                              description='采集高度（像素）'),
        DeclareLaunchArgument('capture_interval', default_value='0.5',
                              description='抓帧间隔（秒）'),
        DeclareLaunchArgument('ocr_confidence_threshold', default_value='0.3',
                              description='OCR 最低置信度阈值'),
        DeclareLaunchArgument('best_of_window', default_value='10',
                              description='累积多少次取置信度最高的发布'),
        DeclareLaunchArgument('show_preview', default_value='true',
                              description='是否显示摄像头预览窗口（true/false）'),
    ]

    # ================================================================
    # 节点 1：核心识别管线节点
    # ================================================================

    recognizer_node = Node(
        package='math_quiz',
        executable='recognizer_node.py',
        name='recognizer_node',
        output='screen',
        parameters=[{
            'camera_device': LaunchConfiguration('camera_device'),
            'camera_width': LaunchConfiguration('camera_width'),
            'camera_height': LaunchConfiguration('camera_height'),
            'capture_interval': LaunchConfiguration('capture_interval'),
            'ocr_confidence_threshold': LaunchConfiguration('ocr_confidence_threshold'),
            'best_of_window': LaunchConfiguration('best_of_window'),
            'show_preview': LaunchConfiguration('show_preview'),
        }],
    )

    # ================================================================
    # 节点 2：结果订阅节点
    # ================================================================

    subscriber_node = Node(
        package='math_quiz',
        executable='result_subscriber.py',
        name='result_subscriber',
        output='screen',
    )

    # ================================================================
    # 组装 LaunchDescription
    # ================================================================

    ld = LaunchDescription([
        *args,
        recognizer_node,
        subscriber_node,
        LogInfo(msg=''),
        LogInfo(msg='========================================'),
        LogInfo(msg='  进阶题：数学题识别系统已启动'),
        LogInfo(msg='  - recognizer_node：摄像头取流→识别→计算→发布'),
        LogInfo(msg='  - result_subscriber：订阅 /calculation_result'),
        LogInfo(msg='  请确保设备 A 正在显示白底黑字数学题'),
        LogInfo(msg='  将摄像头对准设备 A 屏幕即可开始识别'),
        LogInfo(msg='========================================'),
        LogInfo(msg=''),
    ])

    return ld
