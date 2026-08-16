"""
可视化模块 —— A* 搜索的静态与动态可视化，包含交互式选点功能
依赖 astar 模块提供算法核心
"""

import random
from typing import List, Tuple, Optional, Set, Dict, Any

import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

from astar算法核心 import (astar_step, _reconstruct_path, astar, astar_with_visited,
                   validate, smooth_path)


# ═══════════════════════════════════════════════════════════
#  共享辅助
# ═══════════════════════════════════════════════════════════

def _grid_to_image(grid: List[List[int]]) -> np.ndarray:
    """将网格转为 RGB 图像：空闲=白(1,1,1)，障碍=黑(0,0,0)"""
    gn = np.asarray(grid, dtype=np.int8)
    rows, cols = gn.shape
    img = np.ones((rows, cols, 3), dtype=np.float64)
    img[gn == 1] = (0.0, 0.0, 0.0)
    return img


def _draw_grid_static(ax, rows: int, cols: int) -> None:
    """绘制网格线和坐标轴"""
    for x in range(cols + 1):
        ax.axvline(x - 0.5, color='lightgray', linewidth=0.5)
    for y in range(rows + 1):
        ax.axhline(y - 0.5, color='lightgray', linewidth=0.5)
    ax.set_xticks(range(cols))
    ax.set_yticks(range(rows))
    ax.set_xticklabels(range(cols))
    ax.set_yticklabels(range(rows))
    ax.tick_params(length=0)


def _draw_start_goal(ax, start: Tuple[int, int], goal: Tuple[int, int]) -> None:
    """在图上标记起点（绿色圆点）和终点（蓝色五角星）"""
    ax.plot(start[1], start[0], marker='o', color='#4CAF50',
            markersize=14, markeredgecolor='#2E7D32',
            markeredgewidth=2, zorder=5)
    ax.plot(goal[1], goal[0], marker='*', color='#2196F3',
            markersize=22, markeredgecolor='#1565C0',
            markeredgewidth=2, zorder=5)


# ═══════════════════════════════════════════════════════════
#  静态可视化（最终结果）
# ═══════════════════════════════════════════════════════════

def visualize(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
    path: Optional[List[Tuple[int, int]]],
    visited: Optional[Set[Tuple[int, int]]] = None,
    *,
    step_size: Optional[float] = None,
    title: str = "A* Pathfinding",
    save_path: Optional[str] = None,
) -> None:
    """
    使用 matplotlib 可视化网格地图与搜索结果（静态最终帧）

    Args:
        grid:       二维网格地图
        start:      起点 (row, col)
        goal:       终点 (row, col)
        path:       A* 规划出的路径点列表，None 表示无路径
        visited:    搜索过程中探索过的节点集合（可选）
        step_size:  路径平滑步长，None 表示不平滑
        title:      图表标题
        save_path:  若提供则保存图片到该路径
    """
    rows, cols = len(grid), len(grid[0])
    img = _grid_to_image(grid)

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(img, origin='upper')
    _draw_grid_static(ax, rows, cols)

    if visited:
        for r, c in visited:
            if (r, c) != start and (r, c) != goal:
                ax.plot(c, r, marker='o', color='lightgray',
                        markersize=8, markeredgewidth=0.5,
                        markeredgecolor='gray', zorder=2)

    legend_elements = [
        mpatches.Patch(facecolor='#4CAF50', label='Start'),
        mpatches.Patch(facecolor='#2196F3', label='Goal'),
        mpatches.Patch(facecolor='black', label='Obstacle'),
        mpatches.Patch(facecolor='lightgray', label='Visited'),
    ]

    if path:
        if step_size is not None and step_size > 0:
            # ── 原始路径：橙色虚线 ──
            orig_ys = [p[0] for p in path]
            orig_xs = [p[1] for p in path]
            ax.plot(orig_xs, orig_ys, marker='s', color='#FFCC80',
                    markersize=6, linewidth=1.5, linestyle='--',
                    zorder=3, label='_nolegend_')

            # ── 平滑路径：红色实线 ──
            smoothed = smooth_path(path, step_size)
            smooth_ys = [p[0] for p in smoothed]
            smooth_xs = [p[1] for p in smoothed]
            ax.plot(smooth_xs, smooth_ys, marker='o', color='#F44336',
                    markersize=8, linewidth=2.5, zorder=4)

            legend_elements += [
                mpatches.Patch(facecolor='#FFCC80', label='Original'),
                mpatches.Patch(facecolor='#F44336', label='Smoothed'),
            ]
            title_extra = f"  |  {len(path)} raw → {len(smoothed)} smooth"
        else:
            # ── 无平滑：红色实线 ──
            path_ys = [p[0] for p in path]
            path_xs = [p[1] for p in path]
            ax.plot(path_xs, path_ys, marker='o', color='#F44336',
                    markersize=10, linewidth=3, zorder=3)
            legend_elements.append(
                mpatches.Patch(facecolor='#F44336', label='Path'))
            title_extra = f"  |  {len(path)} steps"
    else:
        legend_elements.append(
            mpatches.Patch(facecolor='#F44336', label='Path'))
        title_extra = "  |  No path found"

    _draw_start_goal(ax, start, goal)

    ax.legend(handles=legend_elements, loc='upper left',
              bbox_to_anchor=(1.02, 1), borderaxespad=0)

    ax.set_title(title + title_extra, fontsize=14, fontweight='bold')
    plt.tight_layout()

    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"[visualize] 图片已保存至 {save_path}")
    plt.show()


# ═══════════════════════════════════════════════════════════
#  动态可视化（逐步搜索过程）
# ═══════════════════════════════════════════════════════════

def animate_search(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
    *,
    interval: float = 0.15,
    step_size: Optional[float] = None,
    title: str = "A* Step-by-Step Search",
    save_path: Optional[str] = None,
) -> Optional[List[Tuple[int, int]]]:
    """
    动态可视化 A* 搜索过程 —— 每扩展一个节点更新一次画面。

    颜色图例:
        起点 ── 绿色圆点　　终点 ── 蓝色五角星
        障碍 ── 黑色　　　　已扩展 ── 浅灰
        Frontier ── 黄色　　当前节点 ── 橙色
        原始路径 ── 橙色虚线　　平滑路径 ── 红色实线

    Args:
        grid:     二维网格地图
        start:    起点 (row, col)
        goal:     终点 (row, col)
        interval: 每帧停顿秒数（默认 0.15s）
        step_size: 路径平滑步长，None 则不启用平滑
        title:    图表标题
        save_path: 若提供则保存最终帧图片

    Returns:
        原始格点路径列表，或 None
    """
    rows, cols = len(grid), len(grid[0])
    img = _grid_to_image(grid)

    plt.ion()
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(img, origin='upper')
    _draw_grid_static(ax, rows, cols)
    _draw_start_goal(ax, start, goal)

    legend_elements = [
        mpatches.Patch(facecolor='#4CAF50', label='Start'),
        mpatches.Patch(facecolor='#2196F3', label='Goal'),
        mpatches.Patch(facecolor='black', label='Obstacle'),
        mpatches.Patch(facecolor='lightgray', label='Closed'),
        mpatches.Patch(facecolor='#FFD54F', label='Frontier'),
        mpatches.Patch(facecolor='#FF9800', label='Current'),
    ]
    ax.legend(handles=legend_elements, loc='upper left',
              bbox_to_anchor=(1.02, 1), borderaxespad=0)

    # ── 动态图层 ──
    closed_plot: Any = None
    frontier_plot: Any = None
    current_plot: Any = None

    step_count = 0
    final_path: Optional[List[Tuple[int, int]]] = None
    last_came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    goal_reached = False

    for state in astar_step(grid, start, goal):
        if state['done']:
            goal_reached = state['found']
            last_came_from = state['came_from']
            break

        step_count += 1

        # 清除上一帧
        for artist in (closed_plot, frontier_plot, current_plot):
            if artist is not None:
                artist.remove()

        # Closed ── 浅灰
        closed_pts = [(c, r) for r, c in state['closed']
                      if (r, c) != start and (r, c) != goal]
        if closed_pts:
            cx, cy = zip(*closed_pts)
            closed_plot = ax.plot(cx, cy, marker='o', color='lightgray',
                                  markersize=10, linestyle='None',
                                  markeredgewidth=0.5, markeredgecolor='gray',
                                  zorder=2)[0]

        # Frontier ── 黄色
        frontier_pts = [(c, r) for r, c in state['frontier']
                        if (r, c) != start and (r, c) != goal]
        if frontier_pts:
            fx, fy = zip(*frontier_pts)
            frontier_plot = ax.plot(fx, fy, marker='o', color='#FFD54F',
                                    markersize=10, linestyle='None',
                                    markeredgewidth=1, markeredgecolor='#F9A825',
                                    zorder=3)[0]

        # 当前节点 ── 橙色
        cur = state['current']
        if cur is not None and cur != start and cur != goal:
            current_plot = ax.plot(cur[1], cur[0], marker='o', color='#FF9800',
                                   markersize=14, linestyle='None',
                                   markeredgewidth=2, markeredgecolor='#E65100',
                                   zorder=4)[0]

        ax.set_title(
            f"{title}\n"
            f"Step {step_count}  |  Closed: {len(state['closed'])}  "
            f"|  Frontier: {len(state['frontier'])}",
            fontsize=12, fontweight='bold',
        )

        plt.tight_layout()
        plt.pause(interval)

    # ── 搜索结束，绘制路径 ──
    if goal_reached:
        last_path = _reconstruct_path(last_came_from, goal)
        final_path = last_path

        if step_size is not None and step_size > 0:
            # 原始路径：橙色虚线
            orig_ys = [p[0] for p in last_path]
            orig_xs = [p[1] for p in last_path]
            ax.plot(orig_xs, orig_ys, marker='s', color='#FFCC80',
                    markersize=6, linewidth=1.5, linestyle='--',
                    zorder=5, label='_nolegend_')

            # 平滑路径：红色实线
            smoothed = smooth_path(last_path, step_size)
            smooth_ys = [p[0] for p in smoothed]
            smooth_xs = [p[1] for p in smoothed]
            ax.plot(smooth_xs, smooth_ys, marker='o', color='#F44336',
                    markersize=8, linewidth=2.5, zorder=6)

            # 更新图例
            legend_elements += [
                mpatches.Patch(facecolor='#FFCC80', label='Original'),
                mpatches.Patch(facecolor='#F44336', label='Smoothed'),
            ]
            ax.legend(handles=legend_elements, loc='upper left',
                      bbox_to_anchor=(1.02, 1), borderaxespad=0)

            title_line2 = (
                f"✓ Path found!  {len(last_path)} raw → "
                f"{len(smoothed)} smooth  |  Explored: {step_count} nodes"
            )
        else:
            path_ys = [p[0] for p in last_path]
            path_xs = [p[1] for p in last_path]
            ax.plot(path_xs, path_ys, marker='o', color='#F44336',
                    markersize=10, linewidth=3, zorder=6)
            legend_elements.append(
                mpatches.Patch(facecolor='#F44336', label='Path'))
            ax.legend(handles=legend_elements, loc='upper left',
                      bbox_to_anchor=(1.02, 1), borderaxespad=0)
            title_line2 = (
                f"✓ Path found!  {len(final_path)} steps  |  "
                f"Explored: {step_count} nodes"
            )

        ax.set_title(
            f"{title}\n{title_line2}",
            fontsize=12, fontweight='bold', color='#2E7D32',
        )
    else:
        ax.set_title(
            f"{title}\n✗ No path found  |  Explored: {step_count} nodes",
            fontsize=12, fontweight='bold', color='#B71C1C',
        )

    plt.tight_layout()
    plt.draw()

    if save_path and final_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"[animate_search] 最终帧已保存至 {save_path}")

    plt.ioff()
    plt.show()
    return final_path


# ═══════════════════════════════════════════════════════════
#  交互式搜索
# ═══════════════════════════════════════════════════════════

def interactive_search(
    grid: Optional[List[List[int]]] = None,
    *,
    rows: int = 10,
    cols: int = 10,
    obstacle_rate: float = 0.20,
    seed: int = 42,
    step_size: Optional[float] = None,
    search_interval: float = 0.15,
) -> Optional[List[Tuple[int, int]]]:
    """
    交互式 A* 路径规划 —— 用户在网格地图上点击选择起终点。

    Args:
        grid:           可选的自定义地图，None 则自动随机生成
        rows, cols:     地图尺寸（仅在 grid=None 时生效）
        obstacle_rate:  障碍物比例（仅在 grid=None 时生效）
        seed:           随机种子（仅在 grid=None 时生效）
        search_interval: 动画每帧间隔秒数

    Returns:
        路径点列表，或 None（不可达/用户取消）
    """
    # ── 生成地图 ──
    if grid is None:
        random.seed(seed)
        grid = [
            [1 if random.random() < obstacle_rate else 0 for _ in range(cols)]
            for _ in range(rows)
        ]
    else:
        rows, cols = len(grid), len(grid[0])

    # ── 打印终端地图 ──
    print("=" * 55)
    print("  Interactive A* — Click to select START and GOAL")
    print("=" * 55)
    print(f"\nMap: {rows}×{cols}  |  Obstacles: {obstacle_rate:.0%}  |  Seed: {seed}")
    print("Grid (· = free, █ = obstacle):")
    for r in range(rows):
        row_str = " ".join("█" if grid[r][c] else "·" for c in range(cols))
        print(f"  {row_str}")

    # ── 阶段 1：点击选点 ──
    img = _grid_to_image(grid)

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(img, origin='upper')
    _draw_grid_static(ax, rows, cols)

    legend_elements = [
        mpatches.Patch(facecolor='black', label='Obstacle'),
        mpatches.Patch(facecolor='white', edgecolor='lightgray', label='Free'),
    ]
    ax.legend(handles=legend_elements, loc='upper left',
              bbox_to_anchor=(1.02, 1), borderaxespad=0)

    fig.suptitle(
        "🖱️  Click:  START (green circle)  →  GOAL (blue star)\n"
        "Close the window to cancel",
        fontsize=13, fontweight='bold', y=0.98,
    )

    plt.tight_layout()
    plt.show(block=False)

    print("\n🖱️  在地图窗口中点击两个点：")
    print("    第 1 次点击 → 起点（显示为绿色圆点）")
    print("    第 2 次点击 → 终点（显示为蓝色五角星）")

    try:
        points = plt.ginput(2, timeout=0, show_clicks=True)
    except Exception:
        points = []

    plt.close(fig)

    if len(points) < 2:
        print("\n✗ 取消：未检测到两次点击（窗口可能被关闭）")
        return None

    # 坐标吸附
    def _snap(pt: Tuple[float, float]) -> Tuple[int, int]:
        col = int(round(pt[0]))
        row = int(round(pt[1]))
        row = max(0, min(row, rows - 1))
        col = max(0, min(col, cols - 1))
        return (row, col)

    start = _snap(points[0])
    goal = _snap(points[1])

    print(f"\n你的选择：")
    print(f"  起点 ({points[0][1]:.1f}, {points[0][0]:.1f}) → 吸附到 {start}")
    print(f"  终点 ({points[1][1]:.1f}, {points[1][0]:.1f}) → 吸附到 {goal}")

    # ── 验证（使用 astar.validate）──
    if start == goal:
        print("\n✗ 起点与终点相同，无需规划")
        return None

    ok, err_msg = validate(grid, start, goal)
    if not ok:
        print(f"\n✗ {err_msg}")
        return None

    # ── 阶段 2：动态搜索 ──
    print("\n▶ 开始搜索...\n")
    path = animate_search(
        grid, start, goal,
        interval=search_interval,
        step_size=step_size,
        title=f"A* Search: {start} → {goal} (Interactive)",
        save_path="astar_result.png",
    )

    if path:
        print(f"\n✓ 路径找到！长度: {len(path)} 步")
        print(f"  路径: {path}")
    else:
        print("\n✗ 未找到可达路径 —— 起点与终点之间被障碍物完全阻隔")

    return path


# ═══════════════════════════════════════════════════════════
#  A* 双图输出（搜索过程 + 最终路径）
# ═══════════════════════════════════════════════════════════

def output_two_figures(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
    *,
    save_prefix: str = "astar_result",
) -> None:
    """
    输出两张 A* matplotlib 绘图：

    - 图1（搜索过程）：浅灰显示已探索节点，红色实线显示路径
    - 图2（最终路径）：仅显示障碍物、起终点、红色路径线

    两张图统一使用：
      起点 ── 绿色圆点    终点 ── 蓝色五角星
      障碍 ── 黑色方块    路径 ── 红色实线
    """
    path, visited = astar_with_visited(grid, start, goal)
    rows, cols = len(grid), len(grid[0])
    img = _grid_to_image(grid)

    # ── 图1：搜索过程（含已探索节点）──
    fig1, ax1 = plt.subplots(figsize=(8, 8))
    ax1.imshow(img, origin='upper')
    _draw_grid_static(ax1, rows, cols)

    if visited:
        for r, c in visited:
            if (r, c) != start and (r, c) != goal:
                ax1.plot(c, r, marker='o', color='lightgray',
                        markersize=8, markeredgewidth=0.5,
                        markeredgecolor='gray', zorder=2)

    if path:
        path_ys = [p[0] for p in path]
        path_xs = [p[1] for p in path]
        ax1.plot(path_xs, path_ys, marker='o', color='#F44336',
                markersize=10, linewidth=3, zorder=4)

    _draw_start_goal(ax1, start, goal)

    legend1 = [
        mpatches.Patch(facecolor='#4CAF50', label='Start'),
        mpatches.Patch(facecolor='#2196F3', label='Goal'),
        mpatches.Patch(facecolor='black', label='Obstacle'),
        mpatches.Patch(facecolor='lightgray', label='Visited'),
        mpatches.Patch(facecolor='#F44336', label='Path'),
    ]
    ax1.legend(handles=legend1, loc='upper left',
              bbox_to_anchor=(1.02, 1), borderaxespad=0)

    n_path = len(path) if path else 0
    n_visit = len(visited) if visited else 0
    result_str = f"Path: {n_path} steps  |  Explored: {n_visit} nodes" if path else f"NO PATH  |  Explored: {n_visit} nodes"
    ax1.set_title(f"A* — Search Process\n{result_str}",
                  fontsize=14, fontweight='bold',
                  color='#2E7D32' if path else '#B71C1C')
    plt.tight_layout()

    save1 = f"{save_prefix}_search.png"
    fig1.savefig(save1, dpi=150, bbox_inches='tight')
    print(f"[A*] 搜索过程图已保存至 {save1}")
    plt.close(fig1)

    # ── 图2：最终路径（仅障碍物 + 起终点 + 红色路径）──
    fig2, ax2 = plt.subplots(figsize=(8, 8))
    ax2.imshow(img, origin='upper')
    _draw_grid_static(ax2, rows, cols)

    if path:
        path_ys = [p[0] for p in path]
        path_xs = [p[1] for p in path]
        ax2.plot(path_xs, path_ys, marker='o', color='#F44336',
                markersize=10, linewidth=3, zorder=4)

    _draw_start_goal(ax2, start, goal)

    legend2 = [
        mpatches.Patch(facecolor='#4CAF50', label='Start'),
        mpatches.Patch(facecolor='#2196F3', label='Goal'),
        mpatches.Patch(facecolor='black', label='Obstacle'),
        mpatches.Patch(facecolor='#F44336', label='Path'),
    ]
    ax2.legend(handles=legend2, loc='upper left',
              bbox_to_anchor=(1.02, 1), borderaxespad=0)

    result_str2 = f"Path: {n_path} steps" if path else "NO PATH"
    ax2.set_title(f"A* — Final Path\n{result_str2}",
                  fontsize=14, fontweight='bold',
                  color='#2E7D32' if path else '#B71C1C')
    plt.tight_layout()

    save2 = f"{save_prefix}_path.png"
    fig2.savefig(save2, dpi=150, bbox_inches='tight')
    print(f"[A*] 最终路径图已保存至 {save2}")
    plt.close(fig2)

    # 重新用 pyplot 打开两张已保存的图片展示
    img1 = plt.imread(save1)
    img2 = plt.imread(save2)

    fig, (ax_a, ax_b) = plt.subplots(1, 2, figsize=(14, 7))
    ax_a.imshow(img1)
    ax_a.set_title("A* — Search Process", fontsize=13, fontweight='bold')
    ax_a.axis('off')
    ax_b.imshow(img2)
    ax_b.set_title("A* — Final Path", fontsize=13, fontweight='bold')
    ax_b.axis('off')
    plt.tight_layout()
    plt.show()


# ═══════════════════════════════════════════════════════════
#  模块自测
# ═══════════════════════════════════════════════════════════

if __name__ == "__main__":
    random.seed(42)
    rows, cols = 8, 8
    grid = [
        [1 if random.random() < 0.20 else 0 for _ in range(cols)]
        for _ in range(rows)
    ]
    start, goal = (0, 0), (rows - 1, cols - 1)
    grid[start[0]][start[1]] = 0
    grid[goal[0]][goal[1]] = 0

    print("visualizer.py 自测 —— 动画演示（含路径平滑 step_size=0.5）")
    path = animate_search(grid, start, goal, interval=0.1, step_size=0.5,
                          title="A* Demo (visualizer self-test)")
    if path:
        print(f"✓ Raw path: {path}")
