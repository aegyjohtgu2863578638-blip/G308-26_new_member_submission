import heapq
import math

import numpy as np


class AStar:
    """
    A* 路径搜索算法。

    在给定的二维网格地图上，从起点到终点搜索一条最短路径。
    仅支持四方向移动（上下左右），每次移动代价为 1。
    """

    # 四方向移动向量：(行偏移, 列偏移, 代价)
    _DIRECTIONS = [
        (-1, 0, 1.0),   # 上
        (1, 0, 1.0),    # 下
        (0, -1, 1.0),   # 左
        (0, 1, 1.0),    # 右
    ]

    def __init__(self, grid: np.ndarray, start: tuple, goal: tuple):
        """
        初始化 A* 搜索器。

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

    @staticmethod
    def _heuristic(a: tuple, b: tuple) -> float:
        """欧几里得距离启发式函数。"""
        dr = a[0] - b[0]
        dc = a[1] - b[1]
        return math.sqrt(dr * dr + dc * dc)

    def _is_valid(self, r: int, c: int) -> bool:
        """检查坐标是否在地图范围内且为空地（非障碍物）。"""
        return 0 <= r < self.rows and 0 <= c < self.cols and self.grid[r, c] == 0

    def _reconstruct_path(self, came_from: dict, current: tuple) -> list:
        """根据前驱字典回溯重建完整路径。"""
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()  # 反转为从起点到终点的顺序
        return path

    def search(self):
        """
        执行 A* 搜索。

        返回
        ----
        path : list of tuple or None
            从起点到终点的坐标列表（包含起终点），找不到路径时返回 None。
        explored_count : int
            从开放集中弹出的节点总数（即实际探索/扩展的节点数）。
        """
        start = self.start
        goal = self.goal

        # 起点或终点是障碍物，直接返回
        if self.grid[start] == 1 or self.grid[goal] == 1:
            return None, 0

        # 开放集：最小堆，元素格式为 (f值, 坐标)
        open_heap = []
        # 将起点加入开放集
        heapq.heappush(open_heap, (self._heuristic(start, goal), start))

        # g_score[node] = 从起点到 node 的已知最短实际代价，初始化为无穷大
        g_score = {start: 0.0}

        # 前驱字典，用于路径回溯
        came_from = {}

        # 已探索节点计数
        explored_count = 0

        while open_heap:
            # 弹出 f 值最小的节点
            _, current = heapq.heappop(open_heap)
            explored_count += 1

            # 到达终点，回溯路径并返回
            if current == goal:
                return self._reconstruct_path(came_from, current), explored_count

            r, c = current

            # 遍历四个方向的邻居
            for dr, dc, move_cost in self._DIRECTIONS:
                nr, nc = r + dr, c + dc
                if not self._is_valid(nr, nc):
                    continue

                neighbor = (nr, nc)
                # 从当前节点经由该边到达邻居的 tentative g 值
                tentative_g = g_score[current] + move_cost

                # 如果找到了更优的路径，则更新
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    # f = g + h
                    f = tentative_g + self._heuristic(neighbor, goal)
                    heapq.heappush(open_heap, (f, neighbor))

        # 开放集为空仍未到达终点，说明无可行路径
        return None, explored_count


if __name__ == '__main__':
    # 简洁的测试用例
    from 地图生成 import generate_map

    grid, start, goal = generate_map()
    astar = AStar(grid, start, goal)
    path, explored = astar.search()

    if path is not None:
        print(f'找到路径，长度 = {len(path)}，探索节点数 = {explored}')
        print(f'起点: {path[0]}，终点: {path[-1]}')
    else:
        print(f'未找到路径，探索节点数 = {explored}')
