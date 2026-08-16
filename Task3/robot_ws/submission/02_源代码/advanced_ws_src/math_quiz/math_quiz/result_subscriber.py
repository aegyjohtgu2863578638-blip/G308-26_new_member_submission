#!/usr/bin/env python3
"""
结果订阅节点：订阅话题 /calculation_result，接收 CalculationResult 消息并在终端输出。

订阅话题：
    /calculation_result (CalculationResult) — 来自 recognizer_node 的识别和计算结果

消息字段：
    expression  — 原始数学表达式
    result      — 计算结果
    confidence  — OCR 识别置信度

功能：
    - 在终端格式化输出原始表达式、计算结果和置信度
    - 同时将结果写入 log.txt 文件，便于提交运行日志

运行方式：
    ros2 run math_quiz result_subscriber.py
    或通过 launch 文件启动
"""

import os
import rclpy
from rclpy.node import Node
from math_quiz.msg import CalculationResult  # 自定义消息类型


class ResultSubscriber(Node):
    """结果订阅节点：接收计算题识别结果并格式化输出。"""

    def __init__(self):
        """初始化订阅者节点。

        订阅 /calculation_result 话题，收到消息时调用 callback 进行处理。
        同时打开 log.txt 文件用于写入运行日志。
        """
        super().__init__('result_subscriber')

        # 创建订阅者：话题 /calculation_result，消息类型 CalculationResult，队列长度 10
        self.subscription = self.create_subscription(
            CalculationResult,
            '/calculation_result',
            self.callback,
            10,
        )

        # 日志文件写入 robot_ws 根目录
        self.log_path = '/home/zzl/robot_ws/log.txt'

        self.get_logger().info(f'Result Subscriber Node 已启动，日志文件: {self.log_path}')
        self.get_logger().info('等待识别结果...')

    def callback(self, msg):
        """订阅回调函数：收到 CalculationResult 消息时自动调用。

        参数：
            msg (CalculationResult)：包含 expression、result、confidence 字段的消息

        输出：
            - 终端日志打印
            - 追加写入 log.txt 文件
        """
        # 格式化输出字符串
        output = (
            f'原始表达式: {msg.expression}  |  '
            f'计算结果: {msg.result}  |  '
            f'置信度: {msg.confidence:.1%}'
        )

        # 终端输出（通过 ROS2 logger）
        self.get_logger().info(f'接收 → {output}')

        # 写入日志文件
        try:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                from datetime import datetime
                timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
                f.write(f'[{timestamp}] {output}\n')
        except Exception as e:
            self.get_logger().warn(f'写入日志文件失败: {e}')


def main(args=None):
    """主函数：初始化 ROS2，创建订阅者节点，进入事件循环。"""
    rclpy.init(args=args)
    node = ResultSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
