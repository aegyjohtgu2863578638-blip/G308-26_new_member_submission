"""
YOLO 目标检测训练脚本
数据集: 3 类 (basket, red, blue)
模型: YOLO11n 预训练权重
任务: 目标检测 (detect)

用法:
    python train.py
"""

import os
import shutil
from pathlib import Path

# 确保工作目录在脚本所在目录
ROOT = Path(__file__).resolve().parent
os.chdir(ROOT)

from ultralytics import YOLO


def main():
    # ── 训练配置 ────────────────────────────────────────────
    MODEL = str(ROOT / "yolo11n.pt")                    # 预训练权重
    DATA = str(ROOT / "ultralytics" / "data" / "data.yaml")  # 数据集配置
    EPOCHS = 80
    IMGSZ = 640
    BATCH = 16
    DEVICE = 0
    PATIENCE = 30
    LR0 = 0.01
    WORKERS = 4

    print(f"[INFO] 工作目录: {ROOT}")
    print(f"[INFO] 模型路径: {MODEL}")
    print(f"[INFO] 数据集路径: {DATA}")

    if not Path(MODEL).exists():
        print(f"[ERROR] 找不到模型文件: {MODEL}")
        return

    # ── 加载模型 ────────────────────────────────────────────
    model = YOLO(MODEL)
    print(f"[INFO] 模型加载完成, task={model.task}")

    # ── 开始训练 ────────────────────────────────────────────
    results = model.train(
        data=DATA,
        epochs=EPOCHS,
        imgsz=IMGSZ,
        batch=BATCH,
        device=DEVICE,
        workers=WORKERS,
        name="custom",
        patience=PATIENCE,
        lr0=LR0,
        cos_lr=True,
        warmup_epochs=3,
        optimizer="auto",
        plots=True,
        save=True,
        exist_ok=True,
        seed=42,
        deterministic=True,
        amp=True,
        close_mosaic=10,
        verbose=True,
    )

    # ── 拷贝 best.pt 到项目根目录 ───────────────────────────
    best_src = ROOT / "runs" / "detect" / "custom" / "weights" / "best.pt"
    if best_src.exists():
        shutil.copy(best_src, ROOT / "best.pt")
        print(f"[INFO] best.pt 已保存到: {ROOT / 'best.pt'}")

    # ── 打印最终指标 ────────────────────────────────────────
    print("\n" + "=" * 60)
    print("训练完成! 输出文件:")
    print(f"  最佳权重: {best_src}")
    print(f"  训练曲线: {ROOT / 'runs' / 'detect' / 'custom' / 'results.png'}")
    print(f"  指标 CSV: {ROOT / 'runs' / 'detect' / 'custom' / 'results.csv'}")
    print("=" * 60)


if __name__ == "__main__":
    main()
