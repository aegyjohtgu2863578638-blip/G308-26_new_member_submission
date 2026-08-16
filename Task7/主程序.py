import time

import matplotlib.pyplot as plt

from 地图生成 import generate_map
from astar算法 import AStar
from 广度优先搜索 import BFS
from 可视化程序 import visualize, visualize_comparison


def format_time(seconds: float) -> str:
    """将秒数格式化为易读的时间字符串（微秒或毫秒）。"""
    if seconds < 1e-3:
        return f'{seconds * 1e6:.2f} μs'
    else:
        return f'{seconds * 1e3:.2f} ms'


def main():
    # ──────────────────────────────────────────────
    # 1. 生成随机地图
    # ──────────────────────────────────────────────
    grid, start, goal = generate_map()
    print('=' * 60)
    print('  A* vs BFS 路径搜索对比')
    print('=' * 60)
    print(f'地图大小: {grid.shape[0]}×{grid.shape[1]}')
    print(f'障碍物比例: {grid.sum() / grid.size:.1%}')
    print(f'起点: {start}，终点: {goal}')
    print('-' * 60)

    # ──────────────────────────────────────────────
    # 2. A* 搜索 + 计时
    # ──────────────────────────────────────────────
    astar = AStar(grid, start, goal)
    t0 = time.perf_counter()
    path_astar, explored_astar = astar.search()
    t1 = time.perf_counter()
    time_astar = t1 - t0

    # ──────────────────────────────────────────────
    # 3. BFS 搜索 + 计时
    # ──────────────────────────────────────────────
    bfs = BFS(grid, start, goal)
    t0 = time.perf_counter()
    path_bfs, explored_bfs = bfs.search()
    t1 = time.perf_counter()
    time_bfs = t1 - t0

    # ──────────────────────────────────────────────
    # 4. 控制台输出结果
    # ──────────────────────────────────────────────
    len_astar = len(path_astar) if path_astar is not None else None
    len_bfs = len(path_bfs) if path_bfs is not None else None

    # A* 结果
    if path_astar is not None:
        print(f'A*   : 路径长度 = {len_astar:>3} 步, '
              f'探索节点 = {explored_astar:>4}, '
              f'耗时 = {format_time(time_astar)}')
    else:
        print(f'A*   : 未找到路径, 探索节点 = {explored_astar:>4}, '
              f'耗时 = {format_time(time_astar)}')

    # BFS 结果
    if path_bfs is not None:
        print(f'BFS  : 路径长度 = {len_bfs:>3} 步, '
              f'探索节点 = {explored_bfs:>4}, '
              f'耗时 = {format_time(time_bfs)}')
    else:
        print(f'BFS  : 未找到路径, 探索节点 = {explored_bfs:>4}, '
              f'耗时 = {format_time(time_bfs)}')

    # 对比分析（两者都找到时）
    if path_astar is not None and path_bfs is not None:
        ratio_len = len_bfs / len_astar
        ratio_exp = explored_bfs / explored_astar
        print('-' * 60)
        print(f'路径长度比 (BFS/A*)  : {ratio_len:.2f}')
        print(f'探索节点比 (BFS/A*)  : {ratio_exp:.2f}')
        print(f'时间复杂度分析: A* 利用启发式函数引导搜索方向，'
              f'通常探索更少节点，在无障碍区域表现尤为显著。')
    elif path_astar is None and path_bfs is None:
        print('-' * 60)
        print('两者均未找到路径 —— 该地图起点与终点可能不连通。')

    print('=' * 60)

    # ──────────────────────────────────────────────
    # 5. 分别显示 A* 和 BFS 的单图窗口
    # ──────────────────────────────────────────────
    visualize(grid, path_astar, start, goal,
              title='A* Result' + (' (No Path)' if path_astar is None else ''))
    visualize(grid, path_bfs, start, goal,
              title='BFS Result' + (' (No Path)' if path_bfs is None else ''))

    # ──────────────────────────────────────────────
    # 6. 并排对比图
    # ──────────────────────────────────────────────
    visualize_comparison(grid, path_astar, path_bfs, start, goal)

    # 显示所有窗口
    plt.show()


if __name__ == '__main__':
    main()
