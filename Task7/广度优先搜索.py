from collections import deque

import numpy as np


class BFS:
    """
    BFS 广度优先路径搜索算法。

    在给定的二维网格地图上，从起点到终点搜索一条最短路径（按步数）。
    仅支持四方向移动（上下左右），每次移动代价为 1。
    """

    # 四方向移动向量：(行偏移, 列偏移)
    _DIRECTIONS = [
        (-1, 0),   # 上
        (1, 0),    # 下
        (0, -1),   # 左
        (0, 1),    # 右
    ]

    def __init__(self, grid: np.ndarray, start: tuple, goal: tuple):
        """
        初始化 BFS 搜索器。

        参数
        ----
        grid : np.ndarray
            二维网格地图，0 表示空地，1 表示障碍物。
        start : tuple of (int, int)
            起点坐标 (行, 列)。
        goal : tuple of (int, int)
            终点坐标 (行, 列)。
        """
        self.grid = grid
        self.rows, self.cols = grid.shape
        self.start = start
        self.goal = goal

    def _in_bounds(self, r: int, c: int) -> bool:
        """检查坐标是否在地图范围内且为空地（非障碍物）。"""
        return 0 <= r < self.rows and 0 <= c < self.cols and self.grid[r, c] == 0

    def _reconstruct_path(self, parent: dict, current: tuple) -> list:
        """根据父节点字典回溯重建从起点到终点的完整路径。"""
        path = [current]
        while current in parent:
            current = parent[current]
            path.append(current)
        path.reverse()  # 反转得到起点 → 终点的顺序
        return path

    def search(self):
        """
        执行 BFS 搜索。

        返回
        ----
        path : list of tuple or None
            从起点到终点的坐标列表（包含起终点），找不到路径时返回 None。
        explored_count : int
            从队列中弹出并检查的节点总数（即实际探索/扩展的节点数）。
        """
        start = self.start
        goal = self.goal

        # 起点或终点是障碍物，直接返回
        if self.grid[start] == 1 or self.grid[goal] == 1:
            return None, 0

        # 使用 deque 作为 FIFO 队列，初始将起点入队
        queue = deque([start])

        # visited 集合记录已访问（已入队或已探索）的节点，避免重复入队
        visited = {start}

        # 父节点字典，key 为子节点，value 为父节点，用于最终路径回溯
        parent = {}

        # ---------- 探索节点计数器 ----------
        # 定义：每从队列中弹出一个节点并检查，计数 +1
        explored_count = 0

        while queue:
            # 从队首弹出节点（FIFO），这是 BFS 的核心
            current = queue.popleft()
            # 弹出即视为"探索"，在此处累加计数
            explored_count += 1

            # 检查是否到达终点
            if current == goal:
                return self._reconstruct_path(parent, current), explored_count

            r, c = current

            # 遍历四个方向的邻居
            for dr, dc in self._DIRECTIONS:
                nr, nc = r + dr, c + dc
                neighbor = (nr, nc)

                # 跳过越界或障碍物节点
                if not self._in_bounds(nr, nc):
                    continue

                # 跳过已访问过的节点（BFS 首次访问即为最短路径）
                if neighbor in visited:
                    continue

                # 标记为已访问，记录父节点，加入队尾
                visited.add(neighbor)
                parent[neighbor] = current
                queue.append(neighbor)

        # 队列为空仍未找到终点，说明无可行路径
        return None, explored_count


if __name__ == '__main__':
    # 简洁的测试用例
    from 地图生成 import generate_map

    grid, start, goal = generate_map()
    bfs = BFS(grid, start, goal)
    path, explored = bfs.search()

    if path is not None:
        print(f'BFS 找到路径，长度 = {len(path)}，探索节点数 = {explored}')
        print(f'起点: {path[0]}，终点: {path[-1]}')
    else:
        print(f'BFS 未找到路径，探索节点数 = {explored}')
