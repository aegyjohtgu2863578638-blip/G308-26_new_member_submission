# Prompt 记录

## Prompt 1（角色设定 + 核心算法）
**输入：**
> 你是一个资深的机器人路径规划专家。请用Python实现一个简单的A*路径规划算法，基于二维网格地图（0表示空闲，1表示障碍）。要求：输入：网格地图（二维列表），起点坐标 (start_x, start_y)，终点坐标 (goal_x, goal_y)；输出：从起点到终点的最短路径点列表；使用欧几里得距离作为启发式函数；先给出核心函数，不包含可视化。

**AI 回复摘要：**
实现了 A* 核心算法，八方向移动（直线代价 1.0，对角线代价 √2），使用 `heapq` 优先队列按 f = g + h 排序，`open_hash` 集合加速成员检查。返回从起点到终点的格点路径列表，包含边界和障碍物防御性检查。

---

## Prompt 2（静态可视化）
**输入：**
> 很好。现在请增加可视化功能，使用 matplotlib 绘制网格地图，并用不同颜色显示：起点（绿色）、终点（红色）、障碍（黑色）、开放节点（浅灰）、最终路径（蓝色高亮）。另外，添加一个 main 函数演示一个 10x10 的随机地图（障碍率20%），并运行可视化。

**AI 回复摘要：**
新增 `visualize()` 函数，使用 `matplotlib.imshow` 绘制网格底图，各颜色标记起终点/障碍/已探索节点/路径。`main()` 生成随机 10×10 地图（seed=42，障碍率 20%），起终点为对角 (0,0)→(9,9)，运行 A* 后输出路径长度和静态图。

---

## Prompt 3（动态扩展过程动画）
**输入：**
> 我想看到算法扩展节点的动态过程，而不是只显示最终结果。请修改可视化，加入 plt.pause(0.1) 每扩展一个节点就更新一次图像，显示当前已探索的节点（灰色）和当前 frontier（黄色）。同时保证最终路径仍然显示。

**AI 回复摘要：**
新增 `astar_step()` 逐步生成器，每扩展一个节点 yield 当前状态（current、closed、frontier、came_from）。新增 `animate_search()`，启用 `plt.ion()` 交互模式，每帧清除上一帧动态图层后重绘关闭集（灰）、前沿集（黄）、当前节点（橙），最后绘制最终路径（蓝）。保留原有 `astar()` 和 `visualize()` 函数。

---

## Prompt 4（交互式选点）
**输入：**
> 增加交互功能，让用户通过鼠标点击在地图上选择起点和终点，然后再运行A*。使用 matplotlib 的 ginput 实现。要求：先显示地图，用户点击两个点后自动规划并显示路径。

**AI 回复摘要：**
新增 `interactive_search()` 函数：先生成/显示地图 → `plt.ginput(2)` 等待两次点击 → 坐标吸附到最近整数格并钳制到有效范围 → 验证障碍物/相同点 → 调用 `animate_search()` 播放搜索动画。`main()` 支持 `--auto` 参数切换自动/交互模式。

---

## Prompt 5（代码重构为三个模块）
**输入：**
> 现在代码在一个文件中变得冗长，请将代码重构为三个模块：astar.py：只包含A*算法核心；visualizer.py：包含绘图和交互函数；main.py：程序入口，生成地图，调用其他模块。保证功能不变，并添加适当的 if __name__ == "__main__"。

**AI 回复摘要：**
拆分为三个独立模块，每个模块有自测入口：
- `astar.py`：DIRECTIONS、`_euclidean()`、`_reconstruct_path()`、`astar()`、`astar_with_visited()`、`astar_step()`、`_astar_impl()`
- `visualizer.py`：`visualize()`、`animate_search()`、`interactive_search()`，依赖 `astar`
- `main.py`：`generate_map()`、`auto_mode()`、`main()`，依赖 `astar` + `visualizer`

---

## Prompt 6（numpy 加速 + 验证 + argparse）
**输入：**
> 请优化以下方面：使用 numpy 加速邻居查找和距离计算；增加起点/终点不可达时的友好错误提示；增加障碍率、地图大小作为命令行参数（argparse）；同时更新 main.py 以支持这些参数。

**AI 回复摘要：**
- numpy 加速：方向偏移用 `np.int32` 数组，代价用 `np.float64` 预计算，`np.flatnonzero(inside)` 只遍历边界内邻居，`np.hypot` 替换 `math.sqrt`，`_grid_to_image()` 用布尔索引
- 新增 `validate()` 返回 `(bool, 错误描述)`，区分越界/障碍物四种错误，提供中文提示
- `main.py` 新增 argparse：`--rows/-r`、`--cols/-c`、`--obstacle-rate/-o`、`--seed/-s`、`--interval/-i`
- `visualizer.py` 和 `main.py` 运行前均调用 `validate()`

---

## Prompt 7（路径平滑）
**输入：**
> 为了更接近真实机器人运动，请添加路径平滑功能：使用简单的插值或折线简化，将路径点按步长 step_size 采样，使得相邻点距离不超过该值。同时，在可视化中显示原始路径（虚线）和平滑后路径（实线）。

**AI 回复摘要：**
- 新增 `smooth_path()`：均匀弧长重采样，计算累计弧长后用 `np.interp` 线性插值，生成间距 ≤ step_size 的浮点坐标序列
- `animate_search()` 和 `visualize()` 增加双路径渲染：原始格点路径为浅蓝虚线 + 小方块标记，平滑路径为深蓝实线 + 圆点标记，图例更新为 "Original" / "Smoothed"
- `main.py` 新增 `--step-size/-t` 参数，默认 None（不平滑），传递到 `auto_mode()` 和 `interactive_search()`
- 命令行新增 `requirements.txt`（matplotlib + numpy）
