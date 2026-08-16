# ROS2 基础题 + 进阶题 详细说明文档

---

## 一、工作空间结构

```
/home/zzl/robot_ws/
├── README.md                    # 项目总览
├── ros2_guide.md                # 本文档
├── log.txt                      # 进阶题运行日志（自动生成）
│
├── basic_ws/                    # 基础题工作空间（独立编译运行）
│   └── src/student_msgs/
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── msg/
│       │   └── StudentInfo.msg
│       ├── student_publisher.py
│       └── student_subscriber.py
│
└── advanced_ws/                 # 进阶题工作空间（独立编译运行）
    └── src/math_quiz/
        ├── CMakeLists.txt
        ├── package.xml
        ├── msg/
        │   └── CalculationResult.msg
        ├── launch/
        │   └── math_quiz.launch.py
        └── math_quiz/
            ├── __init__.py
            ├── recognizer_node.py
            └── result_subscriber.py
```

---

## 二、环境依赖

| 依赖 | 说明 |
|------|------|
| Ubuntu 22.04 | 操作系统 |
| ROS2 Humble | 机器人中间件 |
| Python 3.10 | 编程语言 |
| OpenCV 4.5.4+ | 摄像头取流 + 图像处理 |
| Tesseract 4.1.1+ | OCR 文字识别 |
| pytesseract | Python Tesseract 绑定 |

```bash
sudo apt install python3-pip tesseract-ocr tesseract-ocr-eng -y
pip3 install pytesseract
```

---

## 三、编译

两个工作空间分别编译，互不影响。

```bash
# 基础题
source /opt/ros/humble/setup.bash
cd /home/zzl/robot_ws/basic_ws
colcon build

# 进阶题
source /opt/ros/humble/setup.bash
cd /home/zzl/robot_ws/advanced_ws
colcon build
```

---

## 四、运行

### 4.1 基础题

需要打开两个终端：

**终端 1（发布者）：**
```bash
source /home/zzl/robot_ws/basic_ws/install/setup.bash
ros2 run student_msgs student_publisher.py
```

**终端 2（订阅者）：**
```bash
source /home/zzl/robot_ws/basic_ws/install/setup.bash
ros2 run student_msgs student_subscriber.py
```

预期输出（终端 2，每秒一条）：
```
[INFO] 接收 -> 学号: 2025115959, 姓名: 周卓立
```

### 4.2 进阶题

#### 设备准备

```
设备 A（自行准备）               设备 B（此电脑）
┌──────────────┐              ┌─────────────────────────┐
│ 白底黑字       │    摄像头    │ recognizer_node          │
│ 数学表达式     │ ←───────── │ 取流→定位→OCR→计算→发布   │
│ Times 字体    │    拍摄     │            ↓              │
│ 字号 ≥72px   │              │ /calculation_result      │
└──────────────┘              │            ↓              │
                              │ result_subscriber        │
                              │ 订阅并打印 + 写 log.txt   │
                              └─────────────────────────┘
```

设备 A 可用 PPT 全屏显示、网页、或任何文本编辑器。关键要求：
- **白底黑字**
- **Times New Roman**（或类似衬线字体）
- **字号足够大**（≥72px，远距离拍摄 OCR 需要高分辨率）
- 表达式格式：`数字 运算符 数字 运算符 数字...`，如 `12×4-132÷3`

#### 一键启动

```bash
source /home/zzl/robot_ws/advanced_ws/install/setup.bash
ros2 launch math_quiz math_quiz.launch.py
```

将摄像头对准设备 A 屏幕即可。

#### 分步启动

**终端 1（识别管线）：**
```bash
source /home/zzl/robot_ws/advanced_ws/install/setup.bash
ros2 run math_quiz recognizer_node.py
```

**终端 2（结果订阅）：**
```bash
source /home/zzl/robot_ws/advanced_ws/install/setup.bash
ros2 run math_quiz result_subscriber.py
```

#### 自定义参数

```bash
ros2 launch math_quiz math_quiz.launch.py \
    camera_device:=1 \
    camera_width:=1920 \
    camera_height:=1080 \
    capture_interval:=0.3
```

---

## 五、自定义消息

### StudentInfo.msg

| 字段 | 类型 | 说明 |
|------|------|------|
| `student_id` | string | 学号 |
| `student_name` | string | 姓名 |

### CalculationResult.msg

| 字段 | 类型 | 说明 |
|------|------|------|
| `expression` | string | OCR 识别到的原始表达式 |
| `result` | string | 自动计算的结果 |
| `confidence` | float64 | OCR 识别置信度 (0.0 ~ 1.0) |

---

## 六、识别与计算流程

```
步骤 1 — 摄像头取流
    cv2.VideoCapture → 读取帧（默认 1280×720，快速循环 30fps）

步骤 2 — 屏幕定位与透视矫正
    灰度化 → 高斯模糊 → Canny 边缘检测
    → findContours + approxPolyDP（拟合四边形）
    → 选择最大四边形 → 四点透视变换 → 正面矫正图
    （定位失败则回退到全帧处理）

步骤 3 — 图像预处理
    高斯模糊 → CLAHE 对比度增强 → 放大到 ≥1200px 宽
    → Otsu 二值化 → 连通域降噪（剔除小噪点）→ 中值滤波 → 白色边框

步骤 4 — OCR 识别
    Tesseract: --psm 7 --oem 3
    字符白名单: 0123456789+-xX*/:÷

步骤 5 — 后处理纠错
    x/X/* → ×     :/ → ÷     —/_ → -
    正则校验: ^\d+[+\-×÷]\d+([+\-×÷]\d+)*$

步骤 6 — 置信度过滤 + 最优选择
    置信度 < 阈值(默认 0.3) → 丢弃
    累积 best_of_window(默认 10) 次有效识别 → 取置信度最高的发布
    检测到题目变化时立即发布当前最优并重新累积

步骤 7 — 表达式计算（两遍扫描，不使用 eval）
    第一遍：从左到右处理 × 和 ÷（高优先级）
    第二遍：从左到右处理 + 和 -（低优先级）

步骤 8 — 发布结果
    构建 CalculationResult → 发布到 /calculation_result
    → result_subscriber 打印并写入 log.txt
```

---

## 七、Launch 参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `camera_device` | 0 | 摄像头设备编号 |
| `camera_width` | 1280 | 采集宽度 |
| `camera_height` | 720 | 采集高度 |
| `capture_interval` | 0.5 | 抓帧间隔（秒） |
| `ocr_confidence_threshold` | 0.3 | OCR 置信度阈值 |
| `best_of_window` | 10 | 累积多少次取置信度最高的发布 |
| `show_preview` | true | 是否显示预览窗口 |

---

## 八、故障排查

| 问题 | 可能原因 | 解决方案 |
|------|----------|----------|
| 找不到自定义消息 | 未 source setup.bash | `source .../install/setup.bash` |
| 摄像头无法打开 | 用户不在 video 组 | `sudo usermod -aG video $USER` |
| OCR 识别率低 | 光照不足/距离太远 | 调高设备 A 亮度，缩短距离 |
| 透视变换失败 | 屏幕定位不准 | 调整角度，让屏幕占画面更大比例 |
| ImportError | 编译后未 source | 重新 source 对应工作空间 |
