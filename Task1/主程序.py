"""
程序入口 —— 生成随机网格地图，调用 A* 算法与可视化模块

Usage:
    python 主程序.py                          # 交互式模式（鼠标点击选起终点）
    python 主程序.py --auto                   # 自动模式（固定起终点，动画演示）
    python 主程序.py --auto -r 15 -c 20       # 15×20 自动模式
    python 主程序.py --auto -o 0.35 -s 123    # 障碍率 35%，种子 123
    python 主程序.py -r 12 -c 12 -o 0.15      # 12×12 交互式，障碍率 15%
"""

import argparse
import random
import sys
from typing import List, Tuple, Optional

from astar算法核心 import astar, validate, smooth_path
from 可视化 import animate_search, interactive_search, output_two_figures


def generate_map(
    rows: int = 10,
    cols: int = 10,
    obstacle_rate: float = 0.20,
    seed: int = 42,
) -> List[List[int]]:
    """生成随机网格地图"""
    random.seed(seed)
    grid = [
        [1 if random.random() < obstacle_rate else 0 for _ in range(cols)]
        for _ in range(rows)
    ]
    return grid


def count_obstacles(grid: List[List[int]]) -> int:
    """统计障碍物数量"""
    return sum(sum(row) for row in grid)


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    """解析命令行参数"""
    parser = argparse.ArgumentParser(
        description="A* 路径规划 —— 二维网格地图可视化演示",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python 主程序.py                              # 交互式：鼠标点击选起终点
  python 主程序.py --auto                       # 自动：固定对角演示
  python 主程序.py --auto -t 0.5                # 自动 + 路径平滑
  python 主程序.py --auto -r 20 -c 30 -t 0.8    # 20×30 自动，步长 0.8
  python 主程序.py -r 12 -c 12 -o 0.30          # 12×12 交互式，30% 障碍
  python 主程序.py --auto -o 0.10 -s 99         # 低障碍率，指定种子
        """,
    )
    parser.add_argument(
        "--auto", "-a",
        action="store_true",
        help="自动模式：固定起终点为 (0,0)→(rows-1,cols-1)，播放搜素动画",
    )
    parser.add_argument(
        "--rows", "-r",
        type=int, default=10, metavar="N",
        help="地图行数（默认: 10）",
    )
    parser.add_argument(
        "--cols", "-c",
        type=int, default=10, metavar="N",
        help="地图列数（默认: 10）",
    )
    parser.add_argument(
        "--obstacle-rate", "-o",
        type=float, default=0.20, metavar="RATE",
        help="障碍物比例，0.0~1.0（默认: 0.20）",
    )
    parser.add_argument(
        "--seed", "-s",
        type=int, default=42, metavar="N",
        help="随机种子，用于复现地图（默认: 42）",
    )
    parser.add_argument(
        "--interval", "-i",
        type=float, default=0.15, metavar="SEC",
        help="动画每帧间隔秒数（默认: 0.15）",
    )
    parser.add_argument(
        "--step-size", "-t",
        type=float, default=None, metavar="DIST",
        help="路径平滑步长（格距单位）。不指定则不启用平滑。"
             " 例: -t 0.5 表示相邻路径点间距 ≤ 0.5 格",
    )
    return parser.parse_args(argv)


def auto_mode(args: argparse.Namespace) -> Optional[List[Tuple[int, int]]]:
    """自动模式：固定起终点，播放搜索动画"""
    rows, cols = args.rows, args.cols
    grid = generate_map(rows, cols, obstacle_rate=args.obstacle_rate, seed=args.seed)

    start = (0, 0)
    goal = (rows - 1, cols - 1)

    # 确保起终点空闲
    grid[start[0]][start[1]] = 0
    grid[goal[0]][goal[1]] = 0

    n_obs = count_obstacles(grid)
    n_free = rows * cols - n_obs

    print("=" * 55)
    print("  A* Pathfinding — Auto Mode")
    print("=" * 55)
    print(f"  Map: {rows}×{cols}  |  Obstacles: {n_obs} ({args.obstacle_rate:.0%})"
          f"  |  Free: {n_free}  |  Seed: {args.seed}")
    if args.step_size is not None:
        print(f"  Smooth: step_size={args.step_size}")
    print(f"  Start: {start}  →  Goal: {goal}")

    # 验证
    ok, err_msg = validate(grid, start, goal)
    if not ok:
        print(f"\n✗ {err_msg}")
        return None

    # 输出 A* 双图：搜索过程 + 最终路径
    output_two_figures(
        grid, start, goal,
        save_prefix="astar_result",
    )

    # 运行动画演示
    path = animate_search(
        grid, start, goal,
        interval=args.interval,
        step_size=args.step_size,
        title=f"A* Search — {rows}×{cols} Map ({args.obstacle_rate:.0%} obstacles)",
        save_path="astar_result_animation.png",
    )

    if path:
        print(f"\n✓ 路径找到！长度: {len(path)} 步")
        if args.step_size is not None:
            smoothed = smooth_path(path, args.step_size)
            print(f"  平滑后: {len(smoothed)} 个路径点 (步长 ≤ {args.step_size})")
    else:
        print("\n✗ 未找到可达路径 —— 起点与终点之间被障碍物完全阻隔")

    return path


def main(argv: Optional[List[str]] = None) -> Optional[List[Tuple[int, int]]]:
    """主入口 —— 解析参数后分发到自动 / 交互模式"""
    args = parse_args(argv)

    # 校验参数范围
    if args.rows < 2 or args.cols < 2:
        print("✗ 错误：地图尺寸至少为 2×2")
        sys.exit(1)
    if not (0.0 <= args.obstacle_rate <= 1.0):
        print("✗ 错误：障碍率必须在 0.0 ~ 1.0 之间")
        sys.exit(1)
    if args.interval <= 0:
        print("✗ 错误：动画间隔必须 > 0")
        sys.exit(1)
    if args.step_size is not None and args.step_size <= 0:
        print("✗ 错误：平滑步长必须 > 0")
        sys.exit(1)

    if args.auto:
        return auto_mode(args)
    else:
        return interactive_search(
            rows=args.rows,
            cols=args.cols,
            obstacle_rate=args.obstacle_rate,
            seed=args.seed,
            step_size=args.step_size,
            search_interval=args.interval,
        )


if __name__ == "__main__":
    main()
