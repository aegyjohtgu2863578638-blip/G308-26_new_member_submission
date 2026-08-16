"""
从训练 results.csv 生成独立的 loss 和 mAP 曲线图

用法:
    python plot_curves.py

输入:
    runs/detect/custom/results.csv  (训练自动生成)

输出:
    loss_curves.png  — train/box_loss, train/cls_loss, train/dfl_loss
    map_curves.png   — metrics/mAP50(B), metrics/mAP50-95(B)
"""

import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
from pathlib import Path

# 确保工作目录正确
ROOT = Path(__file__).resolve().parent
os.chdir(ROOT)

# ── 中文字体设置 ────────────────────────────────────────────
plt.rcParams["font.sans-serif"] = ["SimHei", "Microsoft YaHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

# ── 配置 ────────────────────────────────────────────────────
CSV_PATH = ROOT / "runs" / "detect" / "custom" / "results.csv"
OUT_DIR = ROOT

# ── Loss 曲线列 ─────────────────────────────────────────────
LOSS_COLS = ["train/box_loss", "train/cls_loss", "train/dfl_loss"]
LOSS_LABELS = ["Box Loss", "Class Loss", "DFL Loss"]
LOSS_COLORS = ["#2196F3", "#4CAF50", "#FF9800"]

# ── mAP 曲线列 ──────────────────────────────────────────────
MAP_COLS = ["metrics/mAP50(B)", "metrics/mAP50-95(B)"]
MAP_LABELS = ["mAP@50", "mAP@50-95"]
MAP_COLORS = ["#E91E63", "#9C27B0"]


def plot_curves(csv_path: Path):
    """主函数：读取 CSV 并绘制两张曲线图"""
    if not csv_path.exists():
        print(f"[ERROR] 找不到 {csv_path}，请先运行 train.py 完成训练")
        return

    df = pd.read_csv(csv_path)
    # 清理列名（去空格）
    df.columns = df.columns.str.strip()

    epochs = df["epoch"].values

    # ── 1. Loss 曲线 ────────────────────────────────────
    fig, ax = plt.subplots(figsize=(10, 6))
    for col, label, color in zip(LOSS_COLS, LOSS_LABELS, LOSS_COLORS):
        if col in df.columns:
            ax.plot(epochs, df[col].values, label=label, color=color, linewidth=2, alpha=0.85)

    ax.set_xlabel("Epoch", fontsize=13)
    ax.set_ylabel("Loss", fontsize=13)
    ax.set_title("Training Loss Curves", fontsize=15, fontweight="bold")
    ax.legend(fontsize=12, loc="upper right")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    save_path = OUT_DIR / "loss_curves.png"
    fig.savefig(save_path, dpi=150)
    plt.close(fig)
    print(f"[OK] loss_curves.png 已保存")

    # ── 2. mAP 曲线 ────────────────────────────────────
    fig, ax = plt.subplots(figsize=(10, 6))
    for col, label, color in zip(MAP_COLS, MAP_LABELS, MAP_COLORS):
        if col in df.columns:
            ax.plot(epochs, df[col].values, label=label, color=color, linewidth=2, alpha=0.85)
            # 标注最终值
            final_val = df[col].iloc[-1]
            ax.annotate(
                f"{final_val:.4f}",
                xy=(epochs[-1], final_val),
                xytext=(5, 5),
                textcoords="offset points",
                fontsize=10,
                color=color,
            )

    ax.set_xlabel("Epoch", fontsize=13)
    ax.set_ylabel("mAP", fontsize=13)
    ax.set_title("mAP Curves", fontsize=15, fontweight="bold")
    ax.legend(fontsize=12, loc="lower right")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    save_path = OUT_DIR / "map_curves.png"
    fig.savefig(save_path, dpi=150)
    plt.close(fig)
    print(f"[OK] map_curves.png 已保存")

    # ── 3. 打印最终指标 ────────────────────────────────
    print("\n" + "=" * 50)
    print("最终训练指标摘要")
    print("=" * 50)
    last = df.iloc[-1]
    for col in LOSS_COLS:
        if col in df.columns:
            print(f"  {col:25s}: {last[col]:.4f}")
    for col in MAP_COLS:
        if col in df.columns:
            print(f"  {col:25s}: {last[col]:.4f}")
    print("=" * 50)


if __name__ == "__main__":
    plot_curves(CSV_PATH)
