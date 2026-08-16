# AprilTag 视觉基准定位系统（Tag36h11）

使用 pupil_apriltags + OpenCV 从摄像头实时检测 AprilTag，输出 ID、中心像素坐标与
相对相机的三维位姿（平移 + 旋转），并在画面上绘制边框、ID 标签和坐标轴。

## 文件说明

| 文件 / 目录 | 作用 |
|---|---|
| [apriltag_pose.py](apriltag_pose.py) | **主程序**：实时检测 + 输出 + 绘制 |
| [self_test.py](self_test.py) | 离线自测（无需摄像头），验证输出数学正确性 |
| [calibrate.py](calibrate.py) | 可选：棋盘格标定相机内参，生成 `calib.json` |
| [make_tag_pdf.py](make_tag_pdf.py) | 生成 A4 打印标签页 `tags_A4.pdf` |
| [tag_data.py](tag_data.py) | 内置 tag36h11 标签图案数据（ID 0~3，self_test.py 与 make_tag_pdf.py 共用） |
| [tags_view/](tags_view/) | 放大的标签预览图（640×640，仅供查看） |
| [test_images/](test_images/) | **测试图片**：5 张实拍输入图（real_01~05） |
| [results/](results/) | **结果图**：实拍标注图（real_01~05）、离线验证图（offline_*）、运行日志 demo_log.txt |
| [test_data.md](test_data.md) | 测试数据表 + 位姿合理性说明（对应评分点） |
| [tags_A4.pdf](tags_A4.pdf) | 打印用标签页（4 个标签，每个 7 cm） |
| [materials/](materials/) | 演示辅助材料：平板全屏显示用的标签图 |

## 环境安装

```bash
pip install pupil-apriltags opencv-python numpy
```

## 快速开始

1. 打印 [tags_A4.pdf](tags_A4.pdf)（打印设置选 **100% / 实际大小**，勿用"适合页面"缩放），
   把标签贴到墙上；打印后请用尺子实测黑框外沿边长（应约 7 cm）。
2. 运行主程序：

```bash
python3 apriltag_pose.py                    # 默认: 摄像头0, 标签边长 18.6 cm (平板实测)
python3 apriltag_pose.py --tag-size 0.07    # 打印页标签 (7 cm); 其他尺寸传实测边长（米）
```

3. 画面按键：`q` / `ESC` 退出，`s` 保存当前帧。

## 命令行参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--camera` | 0 | 摄像头编号 |
| `--width/--height` | 1280/720 | 期望画面分辨率 |
| `--tag-size` | 0.186 | 标签物理边长（米），默认按平板实测 18.6 cm；打印页标签传 0.07 |
| `--family` | tag36h11 | AprilTag 家族 |
| `--calib` | 无 | 标定文件路径（见下文"内参标定"） |

## 输出说明

终端每帧打印每个 Tag：

```
[ID  0] center=( 612.3,  301.8) px | t=(-0.012,  0.003,  0.342) m | RPY=(  2.1,  -3.5,  12.3) deg
```

画面绘制：

- **绿色四边形** —— Tag 边框；**黄色圆点** —— 中心像素坐标
- **ID 标签** —— 显示在 Tag 上方角点处
- **坐标轴** —— 标签坐标系三条轴（长度 = 标签边长）：X 红、Y 绿、Z 蓝
- **位姿文本** —— 相机坐标系下的平移 t（米）与欧拉角 RPY（度）

坐标约定：

- 像素坐标：图像左上角为原点，x 向右、y 向下
- 相机坐标系：光心为原点，x 右、y 下、z 沿光轴指向前方
- 标签坐标系：标签中心为原点，x 右、y 下，z 垂直标签平面**指向相机**
- 位姿关系：`p_cam = R · p_tag + t`，即 t 是"标签在相机坐标系中的位置"

## 相机内参

位姿估计（PnP）需要相机内参。程序默认按"水平视场角 70°、主点在图像中心"给出近似
内参，**绝对尺度会有误差**（深度几成比例的偏差）。要精确位姿，用 [calibrate.py](calibrate.py)
标定一次：

```bash
# 1) 打印一张 9x6 内角点的棋盘格并量好每格边长（米）
python3 calibrate.py --square 0.025
# 2) 角点变绿时按 s 采集 15+ 张（不同角度），按 c 计算，生成 calib.json
# 3) 用标定内参运行主程序
python3 apriltag_pose.py --calib calib.json
```

## 离线自测（实验证据）

```bash
python3 self_test.py
```

用内置标签图案合成已知位姿的画面，与真值比对，结果 **全部 PASS**：

- **场景 1（正对）**：ID 0~3 全部识别正确；中心坐标误差 < 1 px；深度 0.0938 m 与
  理论值 `d = fx · tag_size / 像素尺寸 = 0.09375 m` 一致；RPY ≈ 0°
- **场景 2（绕 Y 轴转 30°，t = [0.02, −0.01, 0.15]）**：恢复 RPY = (−0.1°, 30.0°, 0°)，
  旋转误差 0.10°；恢复 t = (0.020, −0.011, 0.150) m，误差 < 1 mm
- 可视化结果保存在 `results/offline_frontal_id0~3.png`、`results/offline_rotated30.png`、
  `results/offline_multi_tag.png`，可直接放进报告

## 提交内容对照

| 要求 | 对应文件 |
|---|---|
| 源代码 | `apriltag_pose.py`（主程序）及 `self_test.py` / `calibrate.py` / `make_tag_pdf.py` / `tag_data.py` |
| 至少 3 张不同姿态测试图片 | `test_images/real_01~05.png`（实拍）+ `results/offline_*.png`（合成，含 30° 旋转姿态） |
| 结果图 | `results/real_01~05.png`（实拍带标注）、`results/offline_*.png` |
| 多 Tag 同时出现 | 代码主循环支持；验证见 `self_test.py` 场景 3 与 `results/offline_multi_tag.png` |
| 运行说明 | 本 README（依赖安装、运行命令、参数、输出说明） |

## 答辩 / 验收要点

1. **AprilTag 原理**：黑框定位 + 内部 6×6 二进制数据区编码 ID（Tag36h11 共 587 个
   合法码，Hamming 距离大、抗误读）。
2. **检测流程**：灰度化 → 自适应阈值/边缘提取 → 四边形拟合（黑框）→ 单应变换校正
   图像 → 解码数据区得 ID → 用 4 个角点 **PnP（solvePnP）** 解位姿。
3. **位姿求解**：已知内参 K 和标签物理边长，由 4 对 2D–3D 点对应解 R、t；t 是标签
   中心在相机坐标系下的位置，旋转以欧拉角 RPY 打印。
4. **为什么用默认内参不准**：内参决定像素 ↔ 方向的映射，视场角假设错误会直接放大
   到深度比例误差；标定后即消除。
5. **常见问题**：检测不到 → 检查光照/反光、标签平整、`--tag-size` 与实物一致；
   位姿抖动 → 手持相机晃动或标签小，可适当远离。

## 依赖版本说明

`pip install pupil-apriltags` 安装的 1.0.x 版本导入名为 `pupil_apriltags`
（代码中写作 `import pupil_apriltags as apriltag`）；若你安装的是旧版（导入名
`apriltag`），把两处 import 改回 `import apriltag` 即可。
