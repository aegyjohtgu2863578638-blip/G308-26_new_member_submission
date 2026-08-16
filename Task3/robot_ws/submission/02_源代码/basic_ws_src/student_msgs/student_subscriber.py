#!/usr/bin/env python3
"""
订阅者节点：订阅话题 student_info，接收 StudentInfo 消息并在终端输出学号和姓名。

话题：
    student_info (StudentInfo) — 订阅来自发布者节点的学生信息

消息字段：
    student_id   — 学号
    student_name — 姓名

运行方式：
    ros2 run student_msgs student_subscriber.py
"""

import rclpy
from rclpy.node import Node
from student_msgs.msg import StudentInfo  # 导入自定义消息类型


class StudentSubscriber(Node):
    """订阅者节点类：订阅 student_info 话题，打印接收到的消息内容。"""

    def __init__(self):
        """初始化订阅者节点。

        创建 subscription 对象，订阅话题 student_info，
        收到消息时自动调用 listener_callback 进行处理。
        """
        super().__init__('student_subscriber')  # 节点名称

        # 创建订阅者：话题名 'student_info'，消息类型 StudentInfo，
        # 回调函数 listener_callback，队列长度 10
        self.subscription = self.create_subscription(
            StudentInfo,
            'student_info',
            self.listener_callback,
            10,
        )

        self.get_logger().info('Student Subscriber Node 已启动，等待消息...')

    def listener_callback(self, msg):
        """订阅回调函数：接收到消息时自动调用，打印学号和姓名。

        参数：
            msg (StudentInfo)：接收到的自定义消息，包含 student_id 和 student_name 字段
        """
        self.get_logger().info(
            f'接收 -> 学号: {msg.student_id}, 姓名: {msg.student_name}'
        )


def main(args=None):
    """主函数：初始化 ROS2，创建节点，进入事件循环。"""
    rclpy.init(args=args)                  # 初始化 rclpy 客户端库
    node = StudentSubscriber()             # 创建订阅者节点实例
    try:
        rclpy.spin(node)                   # 进入事件循环，等待消息回调
    except KeyboardInterrupt:
        pass                               # 用户按 Ctrl+C，正常退出
    finally:
        node.destroy_node()                # 销毁节点
        rclpy.shutdown()                   # 关闭 rclpy


if __name__ == '__main__':
    main()
