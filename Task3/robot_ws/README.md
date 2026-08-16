# ROS2 基础题 + 进阶题

两个独立的 ROS2 工作空间。

---

## 目录结构

```
robot_ws/
├── README.md                    # 本文件
├── ros2_guide.md                # 详细说明文档
├── log.txt                      # 进阶题运行日志（自动生成）
│
├── basic_ws/                    # 【基础题】独立工作空间
│   └── src/student_msgs/
│       ├── msg/StudentInfo.msg
│       ├── student_publisher.py
│       └── student_subscriber.py
│
└── advanced_ws/                 # 【进阶题】独立工作空间
    └── src/math_quiz/
        ├── msg/CalculationResult.msg
        ├── launch/math_quiz.launch.py
        └── math_quiz/
            ├── recognizer_node.py      # 核心识别管线
            └── result_subscriber.py    # 结果订阅
```

---

## 环境依赖

```bash
sudo apt install python3-pip tesseract-ocr tesseract-ocr-eng -y
pip3 install pytesseract
```

---

## 基础题

### 编译

```bash
source /opt/ros/humble/setup.bash
cd /home/zzl/robot_ws/basic_ws
colcon build
source install/setup.bash
```

### 运行

```bash
# 终端 1
source /home/zzl/robot_ws/basic_ws/install/setup.bash
ros2 run student_msgs student_publisher.py

# 终端 2
source /home/zzl/robot_ws/basic_ws/install/setup.bash
ros2 run student_msgs student_subscriber.py
```

预期：终端 2 每秒打印 `接收 -> 学号: 2025115959, 姓名: 周卓立`

---

## 进阶题

### 架构

```
设备 A                        设备 B（此电脑）
┌──────────────┐             ┌─────────────────────────┐
│ 自行准备       │   摄像头    │ recognizer_node          │
│ 白底黑字       │ ←──────── │ 取流→定位→OCR→计算→发布   │
│ 数学表达式     │   拍摄     │            ↓              │
│              │             │ /calculation_result      │
│ (如 PPT/网页) │             │            ↓              │
└──────────────┘             │ result_subscriber        │
                             │ 订阅并打印结果            │
                             └─────────────────────────┘
```

设备 A 要求：白底黑字、Times New Roman 字体（或类似衬线字体）、字号 ≥72px

### 编译

```bash
source /opt/ros/humble/setup.bash
cd /home/zzl/robot_ws/advanced_ws
colcon build
source install/setup.bash
```

### 运行

```bash
source /home/zzl/robot_ws/advanced_ws/install/setup.bash
ros2 launch math_quiz math_quiz.launch.py
```

自定义参数：
```bash
ros2 launch math_quiz math_quiz.launch.py \
    camera_device:=1 \
    camera_width:=1920 \
    camera_height:=1080
```

---

## 自定义消息

### StudentInfo.msg

```
string student_id    # 学号
string student_name  # 姓名
```

### CalculationResult.msg

```
string expression     # 原始表达式
string result         # 计算结果
float64 confidence    # OCR 置信度
```

---

## 识别流程

```
摄像头取流 → 屏幕定位(轮廓+透视变换) → 预处理(CLAHE+二值化+降噪)
→ OCR(Tesseract) → 后处理纠错 → 正则校验 → 置信度过滤
→ 表达式计算(两遍扫描) → 发布 /calculation_result
```

---

## Launch 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `camera_device` | 0 | 摄像头编号 |
| `camera_width` | 1280 | 采集宽度 |
| `camera_height` | 720 | 采集高度 |
| `capture_interval` | 0.5 | 抓帧间隔 |
| `ocr_confidence_threshold` | 0.3 | OCR 置信度阈值 |
| `best_of_window` | 10 | 累积多少次取置信度最高的发布 |
| `show_preview` | true | 是否显示预览窗口 |
