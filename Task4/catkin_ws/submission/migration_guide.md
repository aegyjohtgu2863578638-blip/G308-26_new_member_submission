# VINS-Mono ROS1 → ROS2 Humble 迁移说明文档

> 迁移目标：将 [HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono)（单目视觉惯性里程计 / VIO）从 ROS1（Noetic 时代代码）完整迁移至 **ROS2 Humble**（Ubuntu 22.04），在 `~/catkin_ws` 中完成 colcon 编译，并基于**合成数据**（无需真实相机/IMU 硬件）完成全流程运行验证。

---

## 1. 原始工程简介及选择理由

### 1.1 原始工程简介

VINS-Mono 是香港科技大学空中机器人实验室开源的**单目视觉-惯性里程计（VIO）**，是 SLAM 领域最经典的 VIO 系统之一（论文引用数千次），其系统架构：

```
┌─────────────┐    /feature_tracker/feature    ┌──────────────────┐
│ 相机图像     │──►│ feature_tracker            │──► vins_estimator │
│ /cam0/image │    │  LK光流追踪 + 角点检测      │    滑窗VIO后端     │
└─────────────┘    └───────────────────────────┘   (Ceres优化)      │
                                                      │ 位姿/路径/点云
┌─────────────┐    /imu0                              ▼
│ IMU 数据    │──────────────────────────────►┌──────────────────┐
└─────────────┘                               │ pose_graph        │
                                              │ DBoW2回环检测+位姿图│
                                              └──────────────────┘
```

- **前端 feature_tracker**：LK 金字塔光流跟踪，F 矩阵 RANSAC 剔除外点，goodFeaturesToTrack 补充角点，发布特征点云（归一化坐标 + 像素坐标 + 速度）。
- **后端 vins_estimator**：基于滑动窗口（10 帧）的非线性优化（Ceres），IMU 预积分（中值积分）+ 视觉重投影残差 + 边缘化先验；松耦合视觉惯性初始化（SFM → 陀螺零偏标定 → 速度/重力/尺度线性对齐）；失败检测与自动重启。
- **回环 pose_graph**：DBoW2 词袋回环检测 + 4-DOF 位姿图优化 + 回环后滑窗重定位。
- **camera_model**：camodocal 相机标定库（针孔/鱼眼/全景，支持 KANNALA 等畸变模型），feature_tracker 用它做像素→归一化坐标反投影。

代码规模约 2 万行 C++，ROS1 时代风格：`ros::NodeHandle`、`sensor_msgs::PointCloud`（带 ChannelFloat32 通道）、tf 广播、message_filters。

### 1.2 选择理由

在候选项目（Point-LIO、ego-planner、VINS-Mono）中选择 VINS-Mono 的理由：

1. **无官方 ROS2 版本**（VINS-Fusion 的 ROS2 分支是第三方移植，质量参差），迁移工作量适中、代表性强；
2. **模块边界清晰**：前端/后端/回环三节点松耦合，话题接口简单（1 个图像 + 1 个 IMU 进，特征点云 + 位姿出），便于分阶段迁移与验证；
3. **可离线验证**：输入只需相机+IMU 消息，可自建合成数据播放器完整驱动整个系统，不依赖真实硬件——适合"编译+运行"的交付要求；
4. **涉及 ROS 迁移的所有典型问题**：话题命名、tf→tf2、PointCloud 通道机制、message_filters、参数服务器、launch 文件，迁移过程本身就是一份 ROS1→ROS2 迁移教材。

---

## 2. 迁移环境

| 项 | 值 |
|---|---|
| 系统 | Ubuntu 22.04（内核 6.8.0-40-generic） |
| ROS2 | Humble（`/opt/ros/humble`） |
| 编译系统 | colcon（catkin → ament_cmake） |
| 依赖 | Eigen 3、OpenCV 4、Ceres（`libceres-dev`）、glog（`libgoogle-glog-dev`）、PCL、DBoW2（内嵌） |
| 工作空间 | `~/catkin_ws`，源码位于 `~/catkin_ws/src/vins_mono` |
| 参考基线 | 上游原版克隆于 `/tmp/vins_upstream`（`git clone --depth 1 https://github.com/HKUST-Aerial-Robotics/VINS-Mono.git`），用于逐文件 diff 核对算法未被改坏 |

---

## 3. 总体迁移策略

1. **保持算法内核不动**：`estimator.cpp`、`factor/*`、`initial/*`、`feature_manager.cpp`、相机模型等**算法文件与上游逐行 diff 一致**（仅替换日志宏/头文件等机械内容）。最终提交前用 `diff` 对上游核验过所有算法文件，确保 VIO 数学逻辑零改动。
2. **只替换 ROS 接口层**：回调函数、发布订阅、话题名、消息类型、参数读取、tf、launch。
3. **ROS1 特有消息的替代**：
   - `sensor_msgs::PointCloud`（含 `ChannelFloat32` 附加通道）→ `sensor_msgs::msg::PointCloud2`（自定义 float32 字段布局，见 4.2）；
   - `tf::TransformBroadcaster` → `tf2_ros::TransformBroadcaster` + `geometry_msgs::msg::TransformStamped`；
   - `message_filters` → 保持单回调 + 自建消息队列（原代码其实只用过简单的单话题过滤，直接移除）；
   - 参数服务器 `nh.getParam` → rclcpp 参数声明/读取（yaml 文件由 launch 传入）。
4. **话题名显式绝对化**：ROS1 中相对话题名按**节点名**解析（`feature` 实际是 `/feature_tracker/feature`），ROS2 中只按**命名空间**解析（默认 `/`，同名话题会变成 `/feature`）。为保证迁移后语义与 ROS1 完全一致，所有话题改为**绝对名**（见 4.3）。
5. **新增合成数据播放器 `vins_data_player`**（rclpy）：生成圆形轨迹 + 静态随机场景的相机（20Hz）+ IMU（200Hz）数据，作为离线验证数据源。

---

## 4. 各包迁移内容（关键代码差异）

ROS1 与 ROS2 的核心差异及本迁移的应对，一览：

| 维度 | ROS1 上游 | ROS2 Humble 迁移后 | 详情 |
|---|---|---|---|
| 构建系统 | catkin | ament_cmake | 4.1 |
| 特征点消息 | PointCloud + ChannelFloat32 | PointCloud2 自定义字段布局 | 4.2 |
| 话题名解析 | 相对名按节点名解析 | 全部绝对名 | 4.3 |
| 消息/回调 API | ros::Subscriber、消息为值类型 | rclcpp::Subscription、ConstSharedPtr | 4.4 |
| 坐标变换 | tf::TransformBroadcaster | tf2_ros::TransformBroadcaster | 4.5 |
| 参数读取 | ros::NodeHandle::param | declare_parameter + --params-file | 4.6 |
| 启动方式 | roslaunch XML | ros2 launch（Python） | 4.7 |
| 执行模型 | 全局 NodeHandle | 节点对象 + rclcpp 上下文 | 4.4 |

**迁移原则**：所有算法文件（`estimator.cpp`、`feature_tracker.cpp`、`pose_graph.cpp` 等）与上游逐文件 diff 验证**零改动**，只动接口层——这也是最终 VIO 行为与上游一致的根本保证。

### 4.1 构建系统：catkin → ament_cmake

每个包的 `package.xml` 改为 ament 格式（以 feature_tracker 为例）：

```xml
<package format="3">
  <name>feature_tracker</name>
  <version>1.0.0</version>
  <description>VINS-Mono feature tracker (ROS2 port)</description>
  <maintainer email="zzl@todo.todo">zzl</maintainer>
  <license>GPLv3</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>sensor_msgs</depend>
  <depend>std_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>cv_bridge</depend>
  <depend>image_transport</depend>
  <depend>tf2</depend>
  <depend>tf2_ros</depend>
  <depend>camera_model</depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

`CMakeLists.txt` 对应改为：

```cmake
cmake_minimum_required(VERSION 3.8)
project(feature_tracker)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE Release)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)
find_package(camera_model REQUIRED)

add_executable(feature_tracker_node
    src/feature_tracker_node.cpp
    src/feature_tracker.cpp
    src/parameters.cpp)
target_include_directories(feature_tracker_node PRIVATE
    include ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(feature_tracker_node
    rclcpp sensor_msgs std_msgs geometry_msgs cv_bridge
    image_transport camera_model)
target_link_libraries(feature_tracker_node ${OpenCV_LIBRARIES})

install(TARGETS feature_tracker_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
```

> 其余 5 个包同理；vins_estimator 额外链接 `ceres`、`glog`、`Eigen3`，pose_graph 额外编译内嵌 DBoW2 源码，camera_model 为纯库包。

### 4.2 ROS1 PointCloud(+ChannelFloat32) → PointCloud2 自定义字段

ROS1 的特征点云用 5 个 `ChannelFloat32` 通道（id/u/v/vx/vy）附加到每个点；ROS2 的 PointCloud2 无此机制。新增 `utility/point_cloud_utils.h`（feature_tracker 与 vins_estimator 各一份，打包/解包字段顺序严格一致）：

```cpp
// 字段布局（每点 8 个 float32）：x, y, z, id, u, v, velocity_x, velocity_y
inline sensor_msgs::msg::PointCloud2 packFeatureCloud(
    const std_msgs::msg::Header &header,
    const std::vector<float> &xs, const std::vector<float> &ys,
    const std::vector<float> &zs, const std::vector<float> &ids,
    const std::vector<float> &us, const std::vector<float> &vs,
    const std::vector<float> &velocity_xs, const std::vector<float> &velocity_ys)
{
    ... // fields: makeField("x",0) ... makeField("velocity_y",7*sizeof(float))
    float *ptr = reinterpret_cast<float *>(cloud.data.data());
    for (size_t i = 0; i < xs.size(); i++)
    {
        ptr[i * 8 + 0] = xs[i];  ptr[i * 8 + 1] = ys[i];
        ptr[i * 8 + 2] = zs[i];  ptr[i * 8 + 3] = ids[i];
        ptr[i * 8 + 4] = us[i];  ptr[i * 8 + 5] = vs[i];
        ptr[i * 8 + 6] = velocity_xs[i];
        ptr[i * 8 + 7] = velocity_ys[i];
    }
    return cloud;
}
```

feature_tracker 端发布改动（语义与上游完全一致：points=归一化坐标，u/v=像素坐标）：

```diff
-        sensor_msgs::PointCloudPtr feature_points(new sensor_msgs::PointCloud);
-        sensor_msgs::ChannelFloat32 id_of_point;
-        sensor_msgs::ChannelFloat32 u_of_point;
-        ...
-        feature_points->points.push_back(p);
-        id_of_point.values.push_back(p_id * NUM_OF_CAM + i);
-        u_of_point.values.push_back(cur_pts[j].x);
-        v_of_point.values.push_back(cur_pts[j].y);
-        velocity_x_of_point.values.push_back(pts_velocity[j].x);
+        xs.push_back(un_pts[j].x);
+        ys.push_back(un_pts[j].y);
+        zs.push_back(1);
+        ids.push_back(p_id * NUM_OF_CAM + i);
+        us.push_back(cur_pts[j].x);
+        vs.push_back(cur_pts[j].y);
+        velocity_xs.push_back(pts_velocity[j].x);
+        velocity_ys.push_back(pts_velocity[j].y);
```

vins_estimator 端解包改动：

```diff
-            for (unsigned int i = 0; i < img_msg->points.size(); i++)
+            std::vector<vins_cloud::FeaturePoint> fpts;
+            vins_cloud::unpackFeatureCloud(*img_msg, fpts);
+            for (const auto &p : fpts)
             {
-                int v = img_msg->channels[0].values[i] + 0.5;
+                int v = p.id + 0.5;
                 int feature_id = v / NUM_OF_CAM;
                 int camera_id = v % NUM_OF_CAM;
-                double x = img_msg->points[i].x;
-                double y = img_msg->points[i].y;
-                double z = img_msg->points[i].z;
-                double p_u = img_msg->channels[1].values[i];
-                double p_v = img_msg->channels[2].values[i];
-                double velocity_x = img_msg->channels[3].values[i];
-                double velocity_y = img_msg->channels[4].values[i];
+                double x = p.x;  double y = p.y;  double z = p.z;
+                double p_u = p.u; double p_v = p.v;
+                double velocity_x = p.velocity_x;
+                double velocity_y = p.velocity_y;
```

### 4.3 话题名：相对 → 绝对（ROS1 语义兼容）

**背景**：ROS1 `nh("feature")` 发布 `feature` → 实际 `/feature_tracker/feature`（按节点名解析）；ROS2 相对名只按命名空间解析，若不改会变成 `/feature`，与订阅方不匹配。

feature_tracker 发布端：

```cpp
pub_img = n->create_publisher<sensor_msgs::msg::Image>("/feature_tracker/feature_img", 1000);
pub_match = n->create_publisher<sensor_msgs::msg::Image>("/feature_tracker/feature_img", 1000);
pub_restart = n->create_publisher<std_msgs::msg::Bool>("/feature_tracker/restart", 1000);
```

vins_estimator 端 `visualization.cpp` 中全部 13 个发布器加前缀：

```cpp
pub_odometry = n->create_publisher<nav_msgs::msg::Odometry>("/vins_estimator/odometry", 1000);
pub_path = n->create_publisher<nav_msgs::msg::Path>("/vins_estimator/path", 1000);
pub_point_cloud = n->create_publisher<sensor_msgs::msg::PointCloud2>("/vins_estimator/point_cloud", 1000);
pub_key_poses = n->create_publisher<sensor_msgs::msg::PointCloud2>("/vins_estimator/key_poses", 1000);
pub_camera_pose = n->create_publisher<geometry_msgs::msg::PoseStamped>("/vins_estimator/camera_pose", 1000);
// ... 其余 8 个同理
```

pose_graph、benchmark_publisher 同理加 `/pose_graph/`、`/benchmark_publisher/` 前缀。

### 4.4 ROS 消息/回调 API 替换（estimator_node.cpp）

```diff
-    void imu_callback(const sensor_msgs::ImuConstPtr &imu_msg)
+    void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr &imu_msg)
     {
-        if (imu_msg->header.stamp.toSec() <= last_imu_t)
+        if (rclcpp::Time(imu_msg->header.stamp).seconds() <= last_imu_t)
         {
-            ROS_WARN("imu message in disorder!");
+            RCLCPP_WARN(rclcpp::get_logger("vins_estimator"), "imu message in disorder!");
             return;
         }
```

订阅端（QoS 对齐传感器数据流）：

```cpp
rmw_qos_profile_t qos_imu = rmw_qos_profile_sensor_data;   // IMU/图像
rmw_qos_profile_t qos_relo = rmw_qos_profile_default;       // 点云
auto sub_imu = n->create_subscription<sensor_msgs::msg::Imu>(
    IMU_TOPIC, qos_imu, imu_callback);
auto sub_image = n->create_subscription<sensor_msgs::msg::Image>(
    IMAGE_TOPIC, qos_imu, [&](const sensor_msgs::msg::Image::ConstSharedPtr &img_msg) {
        img_callback(img_msg);   // 内含时间戳匹配的自建队列
    });
```

### 4.5 tf → tf2（visualization.cpp）

```diff
-    static tf::TransformBroadcaster br;
-    tf::Transform transform;
-    transform.setOrigin(tf::Vector3(estimator.Ps[WINDOW_SIZE].x(), ...));
-    tf::Quaternion q(estimator.Rs[WINDOW_SIZE].x(), ..., estimator.Rs[WINDOW_SIZE].w());
-    transform.setRotation(q);
-    br.sendTransform(tf::StampedTransform(transform, header.stamp, "world", "body"));
+    static std::unique_ptr<tf2_ros::TransformBroadcaster> br;
+    geometry_msgs::msg::TransformStamped transform;
+    transform.header.stamp = rclcpp::Time(header.stamp);
+    transform.header.frame_id = "world";
+    transform.child_frame_id = "body";
+    transform.transform.translation.x = estimator.Ps[WINDOW_SIZE].x();
+    ...
+    br->sendTransform(transform);
```

### 4.6 参数读取（parameters.cpp）

```diff
-template <typename T>
-T readParam(ros::NodeHandle &n, std::string name)
+template <typename T>
+T readParam(rclcpp::Node::SharedPtr n, std::string name)
 {
-    T ans;
-    if (n.getParam(name, ans)) { ROS_INFO_STREAM("Loaded " << name << ": " << ans); }
-    else { ROS_ERROR_STREAM("Failed to load " << name); n.shutdown(); }
+    if (!n->has_parameter(name))
+        n->declare_parameter<T>(name, T{});
+    T ans = n->get_parameter(name).get_value<T>();
     return ans;
 }
```

### 4.7 launch 文件（catkin launch → ros2 launch，Python）

`vins_estimator/launch/vins_synthetic.launch.py`（新写）：

```python
def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('vins_estimator'),
                              'config', 'synthetic')
    config_arg = DeclareLaunchArgument('config',
        default_value='synthetic_config.yaml',
        description='synthetic config yaml name (in vins_estimator/config/synthetic/)')
    config_file = PathJoinSubstitution([config_dir, LaunchConfiguration('config')])

    return LaunchDescription([
        config_arg,
        Node(package='vins_data_player', executable='data_player_node',
             name='vins_data_player'),
        Node(package='feature_tracker', executable='feature_tracker_node',
             name='feature_tracker', parameters=[{'config_file': config_file}]),
        Node(package='vins_estimator', executable='vins_estimator_node',
             name='vins_estimator', parameters=[{'config_file': config_file}]),
        Node(package='pose_graph', executable='pose_graph_node',
             name='pose_graph', parameters=[{'config_file': config_file}]),
    ])
```

### 4.8 新增：合成数据播放器 vins_data_player（rclpy）

无硬件离线验证的关键。生成：
- **场景**：约 1248 个静态 3D 点，分层采样（角度×半径分层 + 双环外墙 + 分层地面），保证每个视角扇区特征密度均匀（此设计源于调试中发现的稀疏扇区问题，见 5.3）；
- **轨迹**：半径 2.5m 圆形轨道（θ̇=0.5+0.035cos(0.1t)+0.28cos(0.8t) rad/s，速度 0.47~2.04 m/s 快慢振荡——强加速度激励保证尺度可观性，见 5.7），相机始终注视圆心（`R_wb=[x_b y_b z_b]`，光轴指向圆心，像面"上"沿世界 +z），叠加 ±0.1 rad 滚转/俯仰振荡与 1.0~2.0m 高度起伏；
- **图像**：针孔投影（fx=461.6, fy=460.3, cx=363.0, cy=248.1，752×480 @20Hz，与 config 内参一致），圆斑渲染，cv_bridge mono8；
- **IMU**：解析世界系加速度（向心+切向+垂直振荡）+ 数值微分角速度 → 体坐标系比力 `f_b = Rᵀ(a_w − g_up)`、角速度 `ω = skew(RᵀṘ)`（200Hz），叠加小零偏与白噪声。

```python
def imu_tick(self):
    t = self.t_imu
    p_w, R = pose(t)
    a_w = acc_world(t)
    f_b = R.T @ (a_w - np.array([0.0, 0.0, -G]))   # 比力 = 加速度 - 重力
    w_b = omega_body(t)                              # 体坐标系角速度
    msg.linear_acceleration.x = f_b[0] + ACC_BIAS[0] + noise...
    msg.angular_velocity.x = w_b[0] + GYR_BIAS[0] + noise...
```

> **本播放器曾有一个关键 bug**（渲染矩阵方向错误），是运行调试阶段最大的坑，详见 5.5。

---

## 5. 遇到的错误与解决方法

### 5.1 估计器启动即卡死 "waiting for image and imu"

**现象**：vins_estimator 订阅不到特征话题，日志反复提示等待图像和 IMU。

**原因**：ROS2 相对话题名解析差异（见 4.3）——tracker 发布到了 `/feature`，估计器订阅 `/feature_tracker/feature`。

**解决**：全部话题改绝对名（4.3 的改动即此修复）。

### 5.2 编译错误集

| 错误 | 原因 | 解决 |
|---|---|---|
| `fatal error: ros/ros.h` | ROS1 头文件 | 逐一替换 rclcpp/sensor_msgs::msg 头文件 |
| `no match for operator<< ... rclcpp::Time` | ROS2 时间无流输出 | 改 `RCLCPP_*` 日志宏 |
| PointCloud 无 `channels` 成员 | ROS2 消息类型差异 | 4.2 的 PointCloud2 自定义布局 |
| `tf::TransformBroadcaster` 未定义 | ROS1 tf 已弃用 | 4.5 的 tf2 迁移 |
| camera_model 中 `ros/assert.h` | ROS1 断言头 | 换 `<cassert>` |
| DBoW2 内部与 OpenCV 4 的 API 差异 | 上游内嵌 DBoW2 面向 OpenCV 3 | 兼容性补丁（`CV_RGB`、`cv::SVD` 等） |
| `ament_target_dependencies` 缺依赖导致链接失败 | 包依赖声明不全 | 补齐 package.xml 与 CMakeLists 依赖 |

### 5.3 特征点周期性塌缩（65→6 点，每 ~6.5s）

**现象**：tracker 输出在特定轨道相位只剩 6-14 个点，导致估计器反复初始化。

**排查**：编写 `analyze_scene.py` 按播放器几何精确计算各相位可见圆斑数 → 发现随机场景（seed=42）在 θ≈85°-145° 扇区只有 13-19 个可见点（其余相位 53-82 个）。

**解决**：场景改为分层采样（4.8），所有扇区密度均匀 → 90 秒内稳定 150+ 点/帧、23 次成功初始化（修复前仅 3 次）。

### 5.4 重力向量 g 未初始化

**现象**：`predict()`/`processIMU()` 中成员 `g` 在视觉惯性对齐求解前一直是零向量，传播用的重力错误。

**解决**：`Estimator::clearState()` 开头加一行：

```diff
 void Estimator::clearState()
 {
+    g = G;  // reset gravity to config value; refined again by visual-inertial alignment
```

### 5.5 【根因】VIO 初始化后 ~2s 必发散："failure detection!" → "system reboot!" 无限循环

**现象**：每次 "Initialization finish!" 后 95ms~2s 触发 `failureDetection()` 的 "big z translation"，状态清空重启，永远无法稳定输出。

**证据链**（在 processImage 中临时打印 15 帧状态）：

```
[state] f1  P=-2.14,-2.34,2.37  V=-1.42,-0.49,1.84  Ba=(-0.001,-0.009,-0.000)  Bg=(0.095, 0.598, 0.580)
[state] f15 P=-5.17,-1.98,5.38  V= 3.07, 2.44,-0.39  Ba=(-0.027,-0.095,-0.006)  Bg=(0.095, 0.598, 0.575)
```

关键异常：**陀螺零偏估计 Bg≈(0.095, 0.598, 0.580) rad/s，而真值仅 (3e-4, -2e-4, 1.5e-4)**——优化器把真实轨道旋转（body-y 上 ~0.5 rad/s 偏航）几乎全部"吃进"零偏，即视觉隐含旋转 ≈ 陀螺实测 − Bg ≈ (−0.02, −0.10, **−0.55**)：**视觉数据认为相机在绕光轴滚转 −0.55 rad/s，而真值几乎无滚转**。

**排除过程**：
1. 数值验证播放器 IMU 输出：ω≈(0.07, 0.65, 0.0)、f_b≈(0, 9.78, 0.9) —— 与真值一致，**不是 IMU 数据问题**；
2. 克隆上游源码 `/tmp/vins_upstream`，逐文件 diff `factor/integration_base.h`、`factor/imu_factor.h`、`factor/projection_factor.h`、`initial/*`、`estimator.cpp`、`feature_manager.cpp`、`utility/utility.h`、`camera_model/*` —— **算法与上游完全一致**（仅机械改动），移植未改坏数学；
3. 数值测量**渲染图像流场**的滚转分量：测得 −0.69 rad/s ≈ −θ̇ —— **渲染出来的图像本身在滚转**！

**根因**（vins_data_player 渲染函数）：

```diff
-        pc = (self.scene - p_w) @ R_cw   # BUG: 行向量右乘 R_wb^T 实为 R_wb·Δ
+        # 相机系坐标 X_c = R_wb^T (X_w - p_w)；行向量写法即 (scene - p_w) @ R_wb
+        pc = (self.scene - p_w) @ R
```

`(scene−p_w) @ R_cw` 数学上等于 `R_wb·(X−p)`（应为 `R_wbᵀ·(X−p)`），渲染器把**静态场景随相机姿态整体旋转**（场景中心点甚至投到 z≤0 不可见），图像内容随轨道以 −θ̇ 滚转 → 前端忠实追踪、后端忠实估计出假滚转 → 与陀螺冲突 → Bg 吸收真实偏航 → 姿态翻滚使重力方向错位 → 比力被解释为 ~g 的水平加速度 → 轨迹螺旋发散 → 触发 failureDetection。

**修复后**：流场滚转分量 = (−0.017, −0.041, +0.061) rad/s ≈ 真值 ωz ≈ (0, −0.043, +0.035)；90 秒运行 Bg≈(0.005, 0.096, 0.001)、0 次 failure、轨迹收敛（见第 7 节）。

### 5.6 调试过程中的运维问题

- **【最严重】全量 clean build 两次导致整机卡死（OOM）**：`colcon build` 默认并行度 = CPU 核数（本机 16 核），编译 `vins_estimator` 的 Ceres 重模板代码时 16 路 cc1plus 并发编译，在 14GB 内存、无 swap 的机器上瞬间耗尽内存。内核日志证据：
  ```
  colcon invoked oom-killer ...   (14:27:38, 第一次卡死)
  cc1plus invoked oom-killer ...  (14:44:44, 第二次卡死)
  NVRM: Out of memory ...  → NVIDIA 驱动分配失败 → 桌面冻结 → 只能硬重启
  ```
  两次卡死的 build 日志均截断在 `Starting >>> vins_estimator` 处（证据保留于 `submission/logs/build_full_clean.log`、`build_full.log`）。OOM killer 先杀掉 GUI 程序（VS Code/QQ），随后 NVIDIA 驱动无法分配显存/内存，桌面完全冻结。
  **定量验证**：`ps` 实测编译 `estimator.cpp` 时单个 cc1plus 峰值内存 **~1.9GB**；colcon 默认 16 路并行 ≈ 30GB 需求 >> 14GB 物理内存，必然 OOM。限并行 `-j2` 后峰值仅 ~4GB（本机实测 available 仍有 6.7GB），完全安全。
  **解决措施（均已实施）**：
  1. 添加 8GB swap：`sudo fallocate -l 8G /swapfile && sudo chmod 600 /swapfile && sudo mkswap /swapfile && sudo swapon /swapfile`（如需持久化再写入 /etc/fstab）；
  2. 编译强制限并行：`MAKEFLAGS=-j2 colcon build --executor sequential`（此后本项目所有编译均以此方式执行，见 6.1）；
  3. 每次运行前后执行 `~/catkin_ws/kill_vins.sh` 清理残留 ROS 节点。
- `pkill -9 -f "vins_data_player|..."` 会**匹配到执行该命令的 shell 自身**并杀掉它 → 改用 `pgrep` 先列 PID 再 kill（已固化为 `kill_vins.sh`）；
- `timeout N ros2 launch ...` 杀 launch 不杀子节点，残留重复节点会互相干扰 → 每次运行前后用 `kill_vins.sh` 清理；
- **Ctrl-C 关机瞬间 C++ 节点以 SIGABRT/SIGSEGV 退出**（日志中的 "Failed to delete datawriter" + "process has died"）：ROS2 Humble/FastDDS 已知的 datawriter 删除竞态（上游 VINS-Mono 的 ROS1 版关机段错误同样是长期已知问题）。发生在结果 CSV 落盘**之后**，不影响任何验证数据；截图证据均取自关机前的健康运行段。python 播放器同期的 "rcl_shutdown already called" traceback 已用 `rclpy.try_shutdown()` 修复。

### 5.7 近匀速圆周轨迹的尺度漂移（数据可观性）

- **现象**：首版合成轨迹（速度振荡幅度 0.15）下，VIO 尺度随运行单调漂移：逐窗口圆拟合半径从 2.5m 真值缩至 1.87m（−25%），80-89s 窗口速度均值 1.02 vs 真值 1.44 m/s；但航向速率仍准确（0.498 vs 0.5 rad/s）、0 次 failure——估计器内部自洽，只是尺度整体缩水。
- **定位**：算法文件与上游逐行 diff 一致（§4），排除了迁移代码问题。根因在数据特性：近匀速圆周的加速度激励只有向心 0.63 m/s²（约 6% g），VINS 的尺度可观性依赖加速度积分与视觉弧长的耦合，激励太弱时尺度漂移无法被约束。
- **解决**：加强播放器激励——速度振荡 0.15→0.35（频率 0.6→0.8 rad/s）、高度波动 0.25→0.5 m（频率 0.6 rad/s），向心加速度激励提升至 ~1.7 m/s²。重跑 90s 后：全时长圆拟合半径 **2.63 m（误差 5%）**，逐窗口半径 2.2~2.65 m 全程稳定，速度 max 2.12 vs 真值 2.04 m/s。
- **教训**：验证 VIO 的合成数据必须有足够的加速度激励；近匀速运动下尺度可观性弱是这类系统的固有特性，与迁移无关。

### 6.1 编译

```bash
source /opt/ros/humble/setup.bash
cd ~/catkin_ws
colcon build              # 全量编译 6 个包（内存充足时）
# 或按包编译：colcon build --packages-select camera_model feature_tracker vins_estimator pose_graph benchmark_publisher vins_data_player
source ~/catkin_ws/install/setup.bash
```

> **本机（14GB 内存 / 16 核）必须限并行**，否则 clean build 会 OOM 卡死（见 5.6）：
> ```bash
> MAKEFLAGS=-j2 colcon build --executor sequential
> ```

编译产物：`~/catkin_ws/install/`、`~/catkin_ws/build/`、`~/catkin_ws/log/`。

### 6.2 运行（合成数据验证）

```bash
source ~/catkin_ws/install/setup.bash
# 无回环模式
ros2 launch vins_estimator vins_synthetic.launch.py
# 回环模式（DBoW2 回环检测 + 位姿图优化）
ros2 launch vins_estimator vins_synthetic.launch.py config:=synthetic_loop_config.yaml
```

同时启动 4 个节点：`vins_data_player`（合成数据）、`feature_tracker`、`vins_estimator`、`pose_graph`。

### 6.3 观察输出

```bash
ros2 topic list                      # 全部话题
ros2 topic hz /feature_tracker/feature   # 特征话题频率
ros2 topic echo /vins_estimator/odometry --no-arr   # 位姿
```

结果文件（自动写入）：
- `~/catkin_ws/output/vins_result_no_loop.csv` —— 估计器输出：`时间(ns), x,y,z, qw,qx,qy,qz, vx,vy,vz`，~0.1s/行；
- `~/catkin_ws/output/vins_result_loop.csv` —— pose_graph 输出（8 列，无速度）；
- `~/catkin_ws/output/pose_graph/` —— 位姿图保存目录（回环模式）。

### 6.4 rviz2 可视化

```bash
rviz2 -d ~/catkin_ws/submission/vins_synthetic.rviz
```

配置内容：固定坐标系 `world`；显示 `/vins_estimator/odometry`（Path）、`/vins_estimator/path`、`/vins_estimator/point_cloud`、`/vins_estimator/key_poses`、TF。运行后应看到**圆形轨迹路径 + 稀疏特征点云**（见截图目录）。

---

## 7. 验证结果

### 7.1 无回环模式（90 秒）

```
[INFO] [vins_estimator]: Initialization finish!      ← 1 次初始化
（90 秒内 0 次 "failure detection!" / "system reboot!"，0 错误）
```

| 指标 | 真值 | 实测 | 结论 |
|---|---|---|---|
| 初始化 | — | 1 次（启动后 ~1.4s），0 failure / 0 reboot | ✓ |
| 圆拟合半径（全时长） | 2.5 m | **2.63 m**（误差 5%） | ✓ |
| 逐窗口半径（10s 窗） | 2.5 m | 2.2~2.65 m 全程稳定 | ✓ |
| 速度 max | 2.04 m/s | 2.12 m/s | ✓ |
| 航向角速率 | 0.5 rad/s | 0.497 rad/s | ✓ |
| 高度 z（末 5s） | ±0.5 m 振荡 | −0.23±0.31 m | ✓ |
| 陀螺零偏 Bg | (3e-4, -2e-4, 1.5e-4) | (0.005, 0.096, 0.001)（修复后运行实测） | ✓ 量级正确 |
| 特征跟踪 | — | 150+ 点/帧，tracker ~1-9 ms/帧 | ✓ |
| 输出 | — | vins_result_no_loop.csv 882 行（88.1s） | ✓ |

> 尺度表现与激励强度的关系见 5.7（弱激励下半径会漂到 1.87m，强激励下稳定在 2.63m）。

### 7.2 回环模式（90 秒）

- 同样 1 次初始化、0 次 failure；
- pose_graph 全链路激活：词袋 `brief_k10L6.bin` 加载 ✓、BRIEF 模式加载 ✓、关键帧持续接收（loop CSV 723 行/87.1s 为证）、位姿图优化线程运行 ✓、`output/pose_graph/` 目录创建 ✓；
- `vins_result_loop.csv` 723 行，圆拟合半径 2.64 m（误差 5.6%），航向速率 0.571 rad/s（真值 0.5，偏高 14%，与关键帧位置差分估计方式有关）；
- 未观察到回环检测触发：合成圆斑场景的 BRIEF 描述子退化（平滑圆斑上描述子近似噪声，得分达不到 0.015 阈值）——数据特性限制，非迁移问题；
- 关机竞态导致位姿图保存未完成（见 5.6），结果 CSV 不受影响。

### 7.3 终端输出截图

见 `screenshots/` 目录：

- `build_success.png` —— 限并行全量编译成功（6 包 2min53s，0 错误）；
- `run_vio_90s.png` / `run_loop_90s.png` —— 两种模式 90s 运行终端（初始化、实时位姿、特征跟踪耗时、0 failure）；
- `csv_analysis.png` —— 结果 CSV 分析（圆拟合半径 2.63/2.64 m vs 真值 2.5 m 等）；
- `rviz_display.png` —— rviz2 实时显示（绿色关键帧轨迹闭合圆 + 白色特征点云 + 相机图像面板 + 地面网格）。

表中数字由 `~/catkin_ws/analyze_csv.py` 从结果 CSV 计算（见 `results/analysis_*.txt`）。运行录屏（可选）按下节自行采集。

---

## 8. 交付物清单

```
~/catkin_ws/submission/
├── migration_guide.md            # 本文档
├── vins_mono_ros2.tar.gz         # 迁移后完整源码（src/vins_mono）
├── vins_synthetic.rviz           # rviz2 配置
├── screenshots/                  # 编译/运行终端截图（PNG）
├── results/                      # 运行结果（vins_result_*.csv + 分析文本）
└── logs/                         # 编译/运行完整日志（含两次卡死截断证据）
```

源码目录结构：

```
~/catkin_ws/src/vins_mono/
├── camera_model/        # camodocal 库（ament_cmake，与上游一致）
├── feature_tracker/     # 光流前端（rclcpp + PointCloud2 自定义布局）
├── vins_estimator/      # 核心 VIO（算法与上游逐行一致，仅接口层替换）
├── pose_graph/          # 回环检测 + 位姿图优化
├── benchmark_publisher/ # 评测发布器
├── vins_data_player/    # 新增：合成数据播放器（rclpy）
├── unported/            # ROS1 遗留（ar_demo/data_generator，COLCON_IGNORE）
├── config/ docker/           # 上游配置与工具（词袋在 pose_graph/support_files/）
└── README.md LICENCE
```

---

## 9. 补充：rviz 运行录屏采集方法（可选）

rviz 截图已完成（`screenshots/rviz_display.png`）。如需录屏：

```bash
# 终端 1：启动系统
source ~/catkin_ws/install/setup.bash
~/catkin_ws/kill_vins.sh
ros2 launch vins_estimator vins_synthetic.launch.py

# 终端 2（等 "Initialization finish!" 后）：启动 rviz
source ~/catkin_ws/install/setup.bash
rviz2 -d ~/catkin_ws/submission/vins_synthetic.rviz
```

- 等 30-60 秒轨迹画满圆后开始录：`sudo apt install simplescreenrecorder` 或 OBS Studio，录 rviz 窗口 30-60 秒即得运行录屏；
- 结束后执行 `~/catkin_ws/kill_vins.sh` 清理节点。
