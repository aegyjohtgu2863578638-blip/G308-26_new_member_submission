"""
A* 路径规划算法 —— 二维网格地图（numpy 加速版）
0 表示空闲栅格，1 表示障碍物
使用欧几里得距离作为启发式函数，仅支持四方向移动（上下左右）
路径严格直角转折，不会出现斜向穿墙
"""

import heapq
from typing import List, Tuple, Optional, Set, Dict, Iterator, Any

import numpy as np

# ═══════════════════════════════════════════════════════════
#  预计算常量（numpy 数组，避免 Python 循环开销）
# ═══════════════════════════════════════════════════════════

# 四方向行列偏移：上、下、左、右
_DIR_DR = np.array([-1, 1, 0, 0], dtype=np.int32)
_DIR_DC = np.array([0, 0, -1, 1], dtype=np.int32)

# 四方向移动代价均为 1.0（无对角线）
_DIR_COST = np.array([1.0, 1.0, 1.0, 1.0], dtype=np.float64)


def _reconstruct_path(came_from: dict, current: Tuple[int, int]) -> List[Tuple[int, int]]:
    """从终点回溯重建路径"""
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def smooth_path(
    path: List[Tuple[int, int]],
    step_size: float = 0.5,
) -> List[Tuple[float, float]]:
    """
    均匀弧长重采样 —— 沿原始路径以 step_size 为间隔插值，
    使相邻点距离不超过 step_size。

    算法：
        1. 计算原始路径每段的欧几里得长度
        2. 沿路径累计距离，在每隔 step_size 处线性插值
        3. 得到均匀间距的浮点坐标序列

    Args:
        path:      A* 输出的格点路径 [(row, col), ...]
        step_size: 期望的相邻点最大间距（格距单位），默认 0.5

    Returns:
        平滑后的浮点路径 [(row, col), ...]，相邻点距离 ≤ step_size

    >>> smooth_path([(0,0), (0,2), (2,2)], step_size=0.5)
    [(0.0, 0.0), (0.0, 0.5), (0.0, 1.0), (0.0, 1.5), (0.0, 2.0), ...]
    """
    if len(path) < 2:
        return [(float(r), float(c)) for r, c in path]

    pts = np.array(path, dtype=np.float64)          # (N, 2)  → (row, col)

    # 每段长度 + 累计弧长
    diffs = np.diff(pts, axis=0)                    # (N-1, 2)
    seg_len = np.hypot(diffs[:, 0], diffs[:, 1])    # (N-1,)
    cum_len = np.concatenate([[0.0], np.cumsum(seg_len)])
    total = cum_len[-1]

    if total <= step_size:
        return [(float(pts[0, 0]), float(pts[0, 1])),
                (float(pts[-1, 0]), float(pts[-1, 1]))]

    # 等间距采样点
    n_pts = max(2, int(np.ceil(total / step_size)) + 1)
    sample_d = np.linspace(0.0, total, n_pts)

    smooth_r = np.interp(sample_d, cum_len, pts[:, 0])
    smooth_c = np.interp(sample_d, cum_len, pts[:, 1])

    return [(float(r), float(c)) for r, c in zip(smooth_r, smooth_c)]


def _to_numpy(grid: List[List[int]]) -> np.ndarray:
    """将二维列表转换为 numpy int8 数组（0=空闲, 1=障碍）"""
    return np.asarray(grid, dtype=np.int8)


# ═══════════════════════════════════════════════════════════
#  输入验证 —— 友好的错误提示
# ═══════════════════════════════════════════════════════════

def validate(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> Tuple[bool, str]:
    """
    验证起点 / 终点是否合法。

    Returns:
        (is_valid, message) —— is_valid 为 True 表示合法；
        否则 message 为友好的错误描述
    """
    gn = _to_numpy(grid)
    rows, cols = gn.shape
    sr, sc = start
    gr, gc = goal

    if not (0 <= sr < rows and 0 <= sc < cols):
        return False, (
            f"起点 {start} 超出地图边界！"
            f"  地图尺寸: {rows}×{cols} (row∈[0,{rows - 1}], col∈[0,{cols - 1}])"
        )
    if not (0 <= gr < rows and 0 <= gc < cols):
        return False, (
            f"终点 {goal} 超出地图边界！"
            f"  地图尺寸: {rows}×{cols} (row∈[0,{rows - 1}], col∈[0,{cols - 1}])"
        )
    if gn[sr, sc] == 1:
        return False, (
            f"起点 {start} 位于障碍物上，无法出发！\n"
            f"  提示：请选择地图中标记为「·」(空闲) 的格子作为起点"
        )
    if gn[gr, gc] == 1:
        return False, (
            f"终点 {goal} 位于障碍物上，无法到达！\n"
            f"  提示：请选择地图中标记为「·」(空闲) 的格子作为终点"
        )
    return True, ""


# ═══════════════════════════════════════════════════════════
#  公共 API
# ═══════════════════════════════════════════════════════════

def astar(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> Optional[List[Tuple[int, int]]]:
    """
    A* 路径规划核心函数

    Args:
        grid:   二维网格地图，0=空闲，1=障碍
        start:  起点坐标 (row, col)
        goal:   终点坐标 (row, col)

    Returns:
        从起点到终点的路径点列表（包含首尾），若不可达则返回 None
    """
    path, _ = _astar_impl(grid, start, goal, collect_visited=False)
    return path


def astar_with_visited(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> Tuple[Optional[List[Tuple[int, int]]], Set[Tuple[int, int]]]:
    """
    A* 路径规划，同时返回搜索过程中所有访问过的节点（用于可视化）

    Returns:
        (path, visited) —— path 为路径点列表或 None，visited 为所有被探索过的节点集合
    """
    return _astar_impl(grid, start, goal, collect_visited=True)


def astar_step(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> Iterator[Dict[str, Any]]:
    """
    A* 逐步搜索生成器，每扩展一个节点 yield 一次当前状态。

    每次 yield 的字典包含:
        current:    当前被弹出的节点 (row, col)
        closed:     已扩展完成的节点集合
        frontier:   开放集中的节点集合
        came_from:  父节点映射
        done:       搜索是否结束
        found:      是否找到路径
    """
    gn = _to_numpy(grid)
    rows, cols = gn.shape
    gr, gc = goal

    closed: Set[Tuple[int, int]] = set()
    empty_state = {
        'current': None, 'closed': closed, 'frontier': set(),
        'came_from': {}, 'done': True, 'found': False,
    }

    # 输入校验
    ok, _ = validate(grid, start, goal)
    if not ok:
        yield empty_state; return

    g_score = {start: 0.0}
    counter = 0
    open_heap = [(0.0, counter, start)]
    open_hash = {start}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

    # 初始状态
    yield {
        'current': None, 'closed': set(), 'frontier': {start},
        'came_from': {}, 'done': False, 'found': False,
    }

    while open_heap:
        _, _, (r, c) = heapq.heappop(open_heap)
        open_hash.discard((r, c))
        closed.add((r, c))

        if r == gr and c == gc:
            yield {
                'current': (r, c), 'closed': set(closed),
                'frontier': set(open_hash), 'came_from': dict(came_from),
                'done': True, 'found': True,
            }
            return

        # ── 向量化邻居查找（4方向）──
        nr = _DIR_DR + r
        nc = _DIR_DC + c

        # 边界掩码
        inside = (0 <= nr) & (nr < rows) & (0 <= nc) & (nc < cols)

        # 只遍历边界内的邻居，校验障碍物
        for i in np.flatnonzero(inside):
            nri, nci = int(nr[i]), int(nc[i])
            if gn[nri, nci] == 1:          # 障碍物
                continue
            neighbor = (nri, nci)
            tentative_g = g_score[(r, c)] + float(_DIR_COST[i])

            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = (r, c)
                g_score[neighbor] = tentative_g
                # numpy hypot 计算启发式距离
                h = np.hypot(nri - gr, nci - gc)
                f_score = tentative_g + h

                if neighbor not in open_hash:
                    counter += 1
                    heapq.heappush(open_heap, (f_score, counter, neighbor))
                    open_hash.add(neighbor)

        yield {
            'current': (r, c), 'closed': set(closed),
            'frontier': set(open_hash), 'came_from': dict(came_from),
            'done': False, 'found': False,
        }

    # 无可达路径
    yield {
        'current': None, 'closed': set(closed),
        'frontier': set(), 'came_from': dict(came_from),
        'done': True, 'found': False,
    }


# ═══════════════════════════════════════════════════════════
#  内部实现
# ═══════════════════════════════════════════════════════════

def _astar_impl(
    grid: List[List[int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
    collect_visited: bool = False,
) -> Tuple[Optional[List[Tuple[int, int]]], Set[Tuple[int, int]]]:
    """A* 内部实现，可选收集 visited 集合"""
    gn = _to_numpy(grid)
    rows, cols = gn.shape
    gr, gc = goal

    visited: Set[Tuple[int, int]] = set()

    ok, _ = validate(grid, start, goal)
    if not ok:
        return None, visited

    sr, sc = start
    if sr == gr and sc == gc:
        return [start], {start} if collect_visited else visited

    g_score = {start: 0.0}
    counter = 0
    open_heap = [(0.0, counter, start)]
    open_hash = {start}

    if collect_visited:
        visited.add(start)

    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}

    while open_heap:
        _, _, (r, c) = heapq.heappop(open_heap)
        open_hash.discard((r, c))

        if r == gr and c == gc:
            return _reconstruct_path(came_from, (r, c)), visited

        # ── 向量化邻居查找（4方向）──
        nr = _DIR_DR + r
        nc = _DIR_DC + c
        inside = (0 <= nr) & (nr < rows) & (0 <= nc) & (nc < cols)

        for i in np.flatnonzero(inside):
            nri, nci = int(nr[i]), int(nc[i])
            if gn[nri, nci] == 1:
                continue
            neighbor = (nri, nci)
            tentative_g = g_score[(r, c)] + float(_DIR_COST[i])

            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = (r, c)
                g_score[neighbor] = tentative_g
                h = np.hypot(nri - gr, nci - gc)
                f_score = tentative_g + h

                if neighbor not in open_hash:
                    counter += 1
                    heapq.heappush(open_heap, (f_score, counter, neighbor))
                    open_hash.add(neighbor)
                    if collect_visited:
                        visited.add(neighbor)

    return None, visited


# ═══════════════════════════════════════════════════════════
#  模块自测
# ═══════════════════════════════════════════════════════════

if __name__ == "__main__":
    # 冒烟测试
    grid = [
        [0, 0, 0, 0, 0],
        [0, 1, 1, 0, 0],
        [0, 0, 0, 1, 0],
        [0, 1, 0, 0, 0],
        [0, 0, 0, 0, 0],
    ]

    # 正常路径
    start, goal = (0, 0), (4, 4)
    path = astar(grid, start, goal)
    print(f"Path: {path}")
    print(f"Length: {len(path) if path else 'N/A'}")

    # 验证函数
    print("\n--- validate() 测试 ---")
    for s, g in [((0, 0), (4, 4)), ((-1, 0), (4, 4)), ((0, 0), (1, 1))]:
        ok, msg = validate(grid, s, g)
        status = "✓ OK" if ok else f"✗ {msg}"
        print(f"  {s} → {g}: {status}")

    # 逐步生成器
    print("\n--- astar_step() 测试 ---")
    for i, state in enumerate(astar_step(grid, start, goal)):
        status = "found" if state['found'] else ("done" if state['done'] else "searching")
        print(f"  step {i}: current={state['current']}, "
              f"closed={len(state['closed'])}, frontier={len(state['frontier'])}, {status}")
        if state['done']:
            break
