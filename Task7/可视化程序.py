import matplotlib
import matplotlib.pyplot as plt
import numpy as np

# 设置中文字体支持（Windows 使用微软雅黑，fallback 到 SimHei）
matplotlib.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'SimSun']
matplotlib.rcParams['axes.unicode_minus'] = False  # 避免负号显示异常


def visualize(grid: np.ndarray, path, start: tuple, goal: tuple, title=None):
    """
    绘制单张地图及路径。

    参数
    ----
    grid : np.ndarray
        二维网格地图，0 为空地，1 为障碍物。
    path : list of tuple or None
        路径坐标列表，为 None 时不绘制路径。
    start : tuple of (int, int)
        起点坐标 (行, 列)。
    goal : tuple of (int, int)
        终点坐标 (行, 列)。
    title : str or None
        图像标题。

    返回
    ----
    fig : matplotlib.figure.Figure
    ax : matplotlib.axes.Axes
    """
    rows, cols = grid.shape
    fig, ax = plt.subplots(figsize=(7, 7))

    # 绘制地图：用二元色彩映射，0=白色(空地)，1=黑色(障碍物)
    ax.imshow(grid, cmap='binary', origin='upper', interpolation='none')

    # 绘制虚线网格线
    for x in range(cols + 1):
        ax.axvline(x - 0.5, color='gray', linestyle='--', linewidth=0.5)
    for y in range(rows + 1):
        ax.axhline(y - 0.5, color='gray', linestyle='--', linewidth=0.5)

    # 绘制路径（红色线条）
    if path is not None and len(path) > 0:
        path_rows = [p[0] for p in path]
        path_cols = [p[1] for p in path]
        ax.plot(path_cols, path_rows, color='red', linewidth=2, label='Path')
        # 路径节点用小圆点标示
        ax.scatter(path_cols, path_rows, color='red', s=15, zorder=5)

    # 起点：绿色圆点
    ax.scatter(start[1], start[0], color='lime', marker='o', s=120,
               edgecolors='black', linewidths=1.5, label='Start', zorder=6)

    # 终点：蓝色星号
    ax.scatter(goal[1], goal[0], color='blue', marker='*', s=200,
               edgecolors='black', linewidths=1.5, label='Goal', zorder=6)

    # 坐标轴设置
    ax.set_xticks(range(cols))
    ax.set_yticks(range(rows))
    ax.set_xticklabels(range(cols))
    ax.set_yticklabels(range(rows))
    ax.set_xlim(-0.5, cols - 0.5)
    ax.set_ylim(rows - 0.5, -0.5)

    ax.legend(loc='upper right')
    if title:
        ax.set_title(title)
    fig.tight_layout()
    return fig, ax


def visualize_comparison(grid: np.ndarray, path_astar, path_bfs,
                         start: tuple, goal: tuple):
    """
    并排对比 A* 与 BFS 的搜索结果。

    参数
    ----
    grid : np.ndarray
        二维网格地图。
    path_astar : list of tuple or None
        A* 算法得到的路径。
    path_bfs : list of tuple or None
        BFS 算法得到的路径。
    start : tuple of (int, int)
        起点坐标 (行, 列)。
    goal : tuple of (int, int)
        终点坐标 (行, 列)。

    返回
    ----
    fig : matplotlib.figure.Figure
    """
    rows, cols = grid.shape
    fig, axes = plt.subplots(1, 2, figsize=(14, 7))

    # 左右两侧分别绘制 A* 和 BFS 的结果，复用 visualize 的绘图逻辑
    for ax, path, subtitle in zip(
        axes,
        [path_astar, path_bfs],
        ['A* Path', 'BFS Path'],
    ):
        # 绘制地图基底
        ax.imshow(grid, cmap='binary', origin='upper', interpolation='none')

        # 虚线网格线
        for x in range(cols + 1):
            ax.axvline(x - 0.5, color='gray', linestyle='--', linewidth=0.5)
        for y in range(rows + 1):
            ax.axhline(y - 0.5, color='gray', linestyle='--', linewidth=0.5)

        # 绘制路径
        if path is not None and len(path) > 0:
            path_rows = [p[0] for p in path]
            path_cols = [p[1] for p in path]
            ax.plot(path_cols, path_rows, color='red', linewidth=2, label='Path')
            ax.scatter(path_cols, path_rows, color='red', s=15, zorder=5)

        # 起点与终点
        ax.scatter(start[1], start[0], color='lime', marker='o', s=120,
                   edgecolors='black', linewidths=1.5, label='Start', zorder=6)
        ax.scatter(goal[1], goal[0], color='blue', marker='*', s=200,
                   edgecolors='black', linewidths=1.5, label='Goal', zorder=6)

        ax.set_xticks(range(cols))
        ax.set_yticks(range(rows))
        ax.set_xticklabels(range(cols))
        ax.set_yticklabels(range(rows))
        ax.set_xlim(-0.5, cols - 0.5)
        ax.set_ylim(rows - 0.5, -0.5)

        ax.legend(loc='upper right')
        ax.set_title(subtitle)

    fig.tight_layout()
    return fig


if __name__ == '__main__':
    from 地图生成 import generate_map
    from astar算法 import AStar
    from 广度优先搜索 import BFS

    grid, start, goal = generate_map()

    # A* 搜索
    astar = AStar(grid, start, goal)
    path_a, _ = astar.search()

    # BFS 搜索
    bfs = BFS(grid, start, goal)
    path_b, _ = bfs.search()

    # 单图
    fig1, _ = visualize(grid, path_a, start, goal, title='A* Result')
    fig1.savefig('A星结果.png', dpi=150)
    print('单图已保存至 A星结果.png')

    # 对比图
    fig2 = visualize_comparison(grid, path_a, path_b, start, goal)
    fig2.savefig('对比图.png', dpi=150)
    print('对比图已保存至 对比图.png')
