cmake_minimum_required(VERSION 3.8)
# 进阶题功能包：摄像头识别数学表达式 → 计算 → ROS2 发布答案
project(math_quiz)

# 编译选项：开启警告
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 生成自定义消息接口
# CalculationResult.msg：包含原始表达式、计算结果和置信度
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CalculationResult.msg"
  DEPENDENCIES std_msgs
)

# 安装 Python 节点脚本到包目录
install(PROGRAMS
  math_quiz/recognizer_node.py
  math_quiz/result_subscriber.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件和资源目录
install(DIRECTORY
  launch
  resource
  DESTINATION share/${PROJECT_NAME}
)

# 安装 Python 包目录（与消息模块安装到同一目录树）
# rosidl_generate_interfaces 将 msg/ 安装到 local/lib/python3.10/dist-packages/
# 因此 __init__.py 和其他模块也需安装到同一路径，确保 import 能正确解析
install(DIRECTORY
  math_quiz
  DESTINATION local/lib/python3.10/dist-packages/
  FILES_MATCHING PATTERN "*.py"
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
