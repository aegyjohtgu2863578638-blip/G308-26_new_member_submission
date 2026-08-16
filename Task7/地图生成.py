import numpy as np


def generate_map(size=20, obstacle_ratio=0.3, start=(1, 1), goal=(18, 18)):
    """
    随机生成一个障碍物地图。

    参数
    ----
    size : int
        地图的边长（size × size）。
    obstacle_ratio : float
        障碍物占总格数的比例。
    start : tuple of (int, int)
        起点坐标 (行, 列)。
    goal : tuple of (int, int)
        终点坐标 (行, 列)。

    返回
    ----
    grid : np.ndarray
        二维 numpy 数组，0 表示空地，1 表示障碍物。
    start : tuple
        起点坐标。
    goal : tuple
        终点坐标。
    """
    total_cells = size * size
    num_obstacles = int(total_cells * obstacle_ratio)
    num_free = total_cells - num_obstacles

    # 使用 numpy.random.choice 生成一维数组，再 reshape 为二维
    flat = np.random.choice(
        [0, 1],
        size=total_cells,
        p=[num_free / total_cells, num_obstacles / total_cells],
    )
    grid = flat.reshape((size, size))

    # 确保起点和终点为空地
    grid[start] = 0
    grid[goal] = 0

    return grid, start, goal
