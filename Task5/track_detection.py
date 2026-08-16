# -*- coding: utf-8 -*-
"""
Robocon 赛道检测任务
====================
处理流程：
    1. 读取赛道图片
    2. HSV 颜色空间阈值提取黄色赛道区域（阈值经直方图分析与采样统计确定）
    3. 形态学处理：开运算去除孤立噪点，闭运算连接黄色虚线之间的断口
    4. 连通域分析：过滤面积过小的残留噪声，得到左右两条赛道边界线
    5. 列扫描法提取中心线：逐行求左右两链各自的质心（每条链的中心线），
       再对质心序列做最小二乘直线拟合，得到笔直的中心线；
       两链拟合直线的中点连线作为车道中线一并输出
    6. 可视化：在原图上绘制链中心线（红色，两条直线）与车道中线（蓝色），
       输出对比图。绿色轮廓按最新需求默认关闭（DRAW_CONTOUR=False），
       需要时改为 True 即可恢复

运行方式：python3 track_detection.py
输出文件：mask_binary.png（二值化结果）、result_comparison.png（原图/二值图/结果图对比）
"""

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")                      # 无显示环境下也能保存图片
import matplotlib.pyplot as plt
from matplotlib import font_manager

# ---------------------------------------------------------------------------
# 参数区（所有可调参数集中于此，便于调试）
# ---------------------------------------------------------------------------
IMG_PATH = "QQ_1786870109128.png"          # 输入图片

# --- HSV 阈值 --------------------------------------------------------------
# 选取依据（详见 opencv_report.md）：
#   H: 场地背景为橙褐色，H≈15~19（直方图主峰）；黄色赛道虚线 H≈20~29，
#      直方图在 H=20 处存在明显间隙，故取 H ∈ [20, 43] 可完整分离赛道与场地。
#   S: 赛道虚线 S 的 5 分位数约 112，取 S > 80 即可覆盖全部虚线及其抗锯齿边缘。
#   V: 赛道中同时存在高亮部分（顶部实心块 V≈151）与偏暗部分（V≈53~71），
#      无法用 V 区分赛道与背景，故不约束 V。
H_LOW, H_HIGH = 20, 43
S_LOW = 80

# --- 形态学 ----------------------------------------------------------------
DILATE_KERNEL = (51, 51)    # 膨胀核（半径 25）：黄色赛道是虚线（93 个片段），
                            # 且链条斜向排布，实测最大二维断口约 45 行，
                            # 半径 25 的膨胀才能把每条链的片段全部连接成
                            # 一个整体连通域（实测验证）
MIN_AREA = 8000             # 连通域面积下限：膨胀后两条链各约 3.4 万像素，
                            # 而噪点块膨胀后仅约 3200 像素，取 8000 可干净剔除
ERODE_KERNEL = (39, 39)     # 腐蚀核（半径 19，小于膨胀半径）：把链收缩回
                            # 接近真实宽度（膨胀+腐蚀 = 不对称闭运算）。
                            # 关键：对称闭运算对带横向错位的斜向虚线链永远
                            # 无法重新连接桥梁（腐蚀半径=膨胀半径时桥梁必然
                            # 断裂），故腐蚀半径必须小于膨胀半径；取 19 时
                            # 实测 456/456 行仍保持双侧重合（最小桥梁约 38px）
OPEN_KERNEL = (3, 3)        # 开运算核：最后对边界做小幅平滑，去除毛刺
                            # 注意：开运算不能放在连接虚线之前，否则会先腐蚀掉
                            # 细小的虚线片段，反而扩大断口（实测教训）

# --- 中心线 -----------------------------------------------------------------
SPLIT_X = 440               # 左右边界线的分界列：左链 x<300，右链 x>700，
                            # 取中间值 440 安全分隔两簇
                            # 中心线为直线：对每条链的逐行质心做最小二乘拟合
                            # （与参考效果图一致——参考图的红线就是直线）

# --- 可视化 -----------------------------------------------------------------
DRAW_CONTOUR = False            # 是否绘制绿色赛道轮廓：题目原要求画绿色轮廓，
                                # 按最新需求"不要绿色边框"默认关闭，改为 True 恢复
CONTOUR_COLOR = (0, 255, 0)     # 赛道轮廓颜色：绿色 (BGR)
CONTOUR_THICK = 2               # 轮廓线宽
CHAIN_COLOR = (0, 0, 255)       # 每条链自身的中心线：红色 (BGR)，与参考效果图一致
CHAIN_THICK = 8                 # 链中心线宽（参考图约 4~5px@0.518 缩放 ≈ 原图 8~10px）
MID_COLOR = (255, 0, 0)         # 两链中点线（车道中线）：蓝色 (BGR)，附加信息
MID_THICK = 3                   # 车道中线宽


# ---------------------------------------------------------------------------
# 辅助函数
# ---------------------------------------------------------------------------
def setup_cjk_font():
    """为 matplotlib 注册系统中文字体，找不到时返回 None（改用英文标签）。"""
    candidates = ["NotoSansCJK-Regular.ttc", "NotoSerifCJK-Bold.ttc",
                  "uming.ttc", "ukai.ttc"]
    for f in font_manager.findSystemFonts():
        if any(c in f for c in candidates):
            font_manager.fontManager.addfont(f)
            return font_manager.FontProperties(fname=f).get_name()
    return None


# ---------------------------------------------------------------------------
# 1. 读取图像
# ---------------------------------------------------------------------------
img = cv2.imread(IMG_PATH)
assert img is not None, f"无法读取图片 {IMG_PATH}"
h, w = img.shape[:2]
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

# ---------------------------------------------------------------------------
# 2. HSV 阈值提取黄色赛道区域
# ---------------------------------------------------------------------------
mask = cv2.inRange(hsv, (H_LOW, S_LOW, 0), (H_HIGH, 255, 255))
print(f"[1] HSV 阈值 (H {H_LOW}-{H_HIGH}, S>{S_LOW}) 得到前景像素: {(mask > 0).sum()}")

# ---------------------------------------------------------------------------
# 3. 形态学处理
# ---------------------------------------------------------------------------
# 3.1 膨胀：黄色赛道是虚线（93 个小片段，最大二维断口约 23px），先膨胀
#     把每条链的虚线片段连接成整体（此时每条链成为一个连通域）
mask = cv2.dilate(mask, np.ones(DILATE_KERNEL, np.uint8))

# 3.2 连通域分析：过滤面积过小的噪声块（原图有零星 1~2px 黄色噪声，
#     膨胀后也不足 2000 像素，远小于两条主链的约 1.9 万像素）
n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
clean = np.zeros_like(mask)
kept = 0
for i in range(1, n):                       # 跳过下标 0 的背景
    if stats[i, cv2.CC_STAT_AREA] >= MIN_AREA:
        clean[labels == i] = 255
        kept += 1
        print(f"    保留连通域: area={stats[i, cv2.CC_STAT_AREA]}, "
              f"bbox=(x{stats[i, cv2.CC_STAT_LEFT]},y{stats[i, cv2.CC_STAT_TOP]},"
              f"w{stats[i, cv2.CC_STAT_WIDTH]},h{stats[i, cv2.CC_STAT_HEIGHT]})")

# 3.3 腐蚀：与膨胀同尺寸，把链收缩回接近真实宽度（膨胀+腐蚀 = 闭运算），
#     同时小噪声已被 3.2 剔除，不会随腐蚀恢复
clean = cv2.erode(clean, np.ones(ERODE_KERNEL, np.uint8))

# 3.4 开运算：小幅平滑边界毛刺（核很小，不会破坏已连接的链）
clean = cv2.morphologyEx(clean, cv2.MORPH_OPEN, np.ones(OPEN_KERNEL, np.uint8))
print(f"[2] 形态学处理后保留 {kept} 条赛道边界线")

# ---------------------------------------------------------------------------
# 4. 列扫描法提取赛道中心线
# ---------------------------------------------------------------------------
# 4.1 逐行扫描：每行黄色像素按 x 分为左右两簇（对应两条赛道链），
#     分别记录两簇各自的质心（即每条链自身的中心线，与参考效果图一致）
valid_l_y, left_c, valid_r_y, right_c = [], [], [], []
for y in range(h):
    xs = np.where(clean[y] > 0)[0]
    if xs.size == 0:
        continue
    left = xs[xs < SPLIT_X]
    right = xs[xs >= SPLIT_X]
    if left.size:
        valid_l_y.append(y)
        left_c.append(left.mean())
    if right.size:
        valid_r_y.append(y)
        right_c.append(right.mean())

# 4.2 直线拟合：对每条链的质心序列做最小二乘直线拟合（x = a*y + b）。
#     赛道两条链本身近似直线延伸，参考效果图的红线也是直线；
#     用拟合直线代替逐行质心折线，中心线笔直无弯曲，同时天然消除逐行抖动
fit_l = np.polyfit(valid_l_y, left_c, 1)    # 左链拟合直线 (斜率, 截距)
fit_r = np.polyfit(valid_r_y, right_c, 1)   # 右链拟合直线 (斜率, 截距)
ys = np.arange(h)
line_l = np.polyval(fit_l, ys)              # 左链中心线（全图高度上的直线）
line_r = np.polyval(fit_r, ys)              # 右链中心线（全图高度上的直线）
line_mid = (line_l + line_r) / 2.0          # 两直线的中点仍是直线 = 车道中线

print(f"[3] 左链中心线 x = {fit_l[0]:.4f}*y + {fit_l[1]:.2f} "
      f"[{line_l.min():.0f},{line_l.max():.0f}], "
      f"右链 x = {fit_r[0]:.4f}*y + {fit_r[1]:.2f} "
      f"[{line_r.min():.0f},{line_r.max():.0f}], "
      f"车道中线 x = {(fit_l[0]+fit_r[0])/2:.4f}*y + {(fit_l[1]+fit_r[1])/2:.2f} "
      f"[{line_mid.min():.1f},{line_mid.max():.1f}] "
      f"(有效扫描行 {len(valid_l_y)}+{len(valid_r_y)}/{h}+{h})")

# ---------------------------------------------------------------------------
# 5. 可视化：红色链中心线（直线） + 蓝色车道中线
# ---------------------------------------------------------------------------
result = img.copy()

# 5.1 赛道轮廓（绿色）：题目原要求绘制绿色轮廓；按最新需求"不要绿色边框"
#     默认关闭，把 DRAW_CONTOUR 改为 True 即可恢复
if DRAW_CONTOUR:
    contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(result, contours, -1, CONTOUR_COLOR, CONTOUR_THICK)

# 5.2 链中心线（红色，两条直线）：用拟合直线在图像顶、底两行的坐标画线段，
#     抗锯齿渲染（LINE_AA）让线条边缘更平滑
for xs in (line_l, line_r):
    cv2.line(result,
             (int(round(xs[0])), 0), (int(round(xs[-1])), h - 1),
             CHAIN_COLOR, CHAIN_THICK, cv2.LINE_AA)

# 5.3 车道中线（蓝色）：两链拟合直线的中点连线（仍是直线），作为附加信息保留
cv2.line(result,
         (int(round(line_mid[0])), 0), (int(round(line_mid[-1])), h - 1),
         MID_COLOR, MID_THICK, cv2.LINE_AA)

# ---------------------------------------------------------------------------
# 6. 保存结果
# ---------------------------------------------------------------------------
cv2.imwrite("mask_binary.png", clean)
print("[4] 已保存 mask_binary.png (二值图)")

# 6.1 三合一对比图：原图 / 二值图 / 最终绘制图
font_name = setup_cjk_font()
labels = ("原图", "二值图（形态学处理后）", "检测结果（红=链中心线，蓝=车道中线）") \
    if font_name else ("Original", "Binary mask", "Result (red=chain center lines, blue=lane center line)")

fig, axes = plt.subplots(1, 3, figsize=(15, 5.2))
for ax, data, title, gray in zip(
        axes,
        [img, clean, result],
        labels,
        [False, True, False]):
    ax.imshow(cv2.cvtColor(data, cv2.COLOR_BGR2RGB) if not gray else data,
              cmap="gray" if gray else None)
    ax.set_title(title, fontproperties=font_name if font_name else None,
                 fontsize=13)
    ax.set_aspect("auto")           # 让图像填满面板，避免默认等比缩放产生的上下留白
    ax.axis("off")
plt.tight_layout()
plt.savefig("result_comparison.png", dpi=150, bbox_inches="tight")
print("[5] 已保存 result_comparison.png (三合一对比图)")
print("完成。")
