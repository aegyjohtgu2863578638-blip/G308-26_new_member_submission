"""
使用训练好的 best.pt 对测试集进行推理，并挑选 5 张最佳结果
"""

import os
import shutil
from pathlib import Path

# 确保工作目录正确
ROOT = Path(__file__).resolve().parent
os.chdir(ROOT)

from ultralytics import YOLO


def main():
    MODEL_PATH = str(ROOT / "best.pt")
    TEST_IMAGES = str(ROOT / "ultralytics" / "data" / "test" / "images")
    OUTPUT_DIR = ROOT / "inference"
    NUM_SELECT = 5  # 精选数量

    if not Path(MODEL_PATH).exists():
        print(f"[ERROR] 找不到 {MODEL_PATH}，请先运行 train.py 完成训练")
        return

    # ── 加载模型 ────────────────────────────────────────────
    model = YOLO(MODEL_PATH)
    print(f"[INFO] 模型加载完成: {MODEL_PATH}")
    print(f"[INFO] 测试图片目录: {TEST_IMAGES}")

    # ── 推理 ────────────────────────────────────────────────
    results = model.predict(
        source=TEST_IMAGES,
        save=True,               # 保存标注图（Python API 必须显式打开）
        save_txt=True,           # 同时保存 txt 标签
        save_conf=True,          # 标签文件包含置信度
        conf=0.25,               # 置信度阈值
        project="inference",
        name="results",
        exist_ok=True,           # 覆盖已有结果
    )

    print(f"[INFO] 共处理 {len(results)} 张图片")

    # ── 精选 5 张最佳结果 ───────────────────────────────────
    # 按检测数量排序，选检测数适中的（最有代表性的结果）
    scored = []
    for r in results:
        num_dets = len(r.boxes) if r.boxes is not None else 0
        avg_conf = float(r.boxes.conf.mean()) if r.boxes is not None and len(r.boxes) > 0 else 0.0
        scored.append((num_dets, avg_conf, r))

    # 优先选有检测且置信度高的
    scored.sort(key=lambda x: (x[0] == 0, -x[0], -x[1]))

    OUTPUT_DIR.mkdir(exist_ok=True)
    selected = 0
    for i, (num_dets, avg_conf, r) in enumerate(scored):
        if selected >= NUM_SELECT:
            break
        # 从 inference/results/ 找对应的标注图
        img_name = Path(r.path).name if r.path else f"img_{i}.jpg"
        src_path = Path("inference/results") / img_name
        if src_path.exists():
            dst_path = OUTPUT_DIR / f"result_{selected+1:02d}_{img_name}"
            shutil.copy(src_path, dst_path)
            print(f"[OK] 精选 {selected+1}: {img_name} "
                  f"(检测数={num_dets}, 平均置信度={avg_conf:.3f})")
            selected += 1

    print(f"\n[INFO] 全部推理结果: {Path('inference/results').resolve()}")
    print(f"[INFO] 精选结果: {OUTPUT_DIR.resolve()}")


if __name__ == "__main__":
    main()
