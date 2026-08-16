#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
生成 A4 打印版 AprilTag 标签页 (Tag36h11, ID 0~3, 每张边长 7 cm)。

运行: python3 make_tag_pdf.py
输出: tags_A4.pdf —— 用 A4 纸 100% 比例打印 (打印设置里关闭"缩放/适合页面")

注意:
  - 打印后请用尺子量一下黑框外沿边长, 应正好 7 cm;
  - 主程序默认 --tag-size 0.07 (米), 与这里的 7 cm 一致;
  - 若打印尺寸有偏差 (打印机缩放), 把实测边长作为 --tag-size 传入即可。
"""

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from tag_data import TAGS

TAG_MM = 70                  # 标签黑框外沿边长: 70 mm
DPI = 300                    # 打印分辨率
MM2PX = DPI / 25.4           # 毫米 -> 像素

A4_W_MM, A4_H_MM = 210, 297
A4 = (int(A4_W_MM * MM2PX), int(A4_H_MM * MM2PX))       # 2480 x 3508
TAG_PX = int(TAG_MM * MM2PX)                            # 827 px
COLS, ROWS = 2, 2

FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def load_tag(tag_id):
    """从 tag_data 读取 8x8 黑框标签图案, 放大到目标尺寸。"""
    tag = TAGS[tag_id]                                   # 8x8, 外沿即黑框
    big = cv2.resize(tag, (TAG_PX, TAG_PX), interpolation=cv2.INTER_NEAREST)
    return Image.fromarray(big).convert("L")             # 0=黑, 255=白


def main():
    page = Image.new("RGB", A4, "white")
    draw = ImageDraw.Draw(page)
    font = ImageFont.truetype(FONT, 42)

    gap_x = (A4[0] - COLS * TAG_PX) // (COLS + 1)        # 水平均分空隙
    gap_y = (A4[1] - ROWS * TAG_PX) // (ROWS + 2)        # 垂直空隙 (多留一行给标题)

    for i in range(COLS * ROWS):
        col, row = i % COLS, i // COLS
        x = gap_x + col * (TAG_PX + gap_x)
        y = gap_y + row * (TAG_PX + gap_y + 70)          # 70px 留给上一行文字

        page.paste(load_tag(i), (x, y))

        caption = f"Tag36h11 ID {i}   边长 {TAG_MM} mm"
        tw = draw.textlength(caption, font=font)
        draw.text((x + (TAG_PX - tw) // 2, y + TAG_PX + 15), caption,
                  font=font, fill="black")

    # 顶部提示
    title = "AprilTag (Tag36h11) —— 请用 A4 纸 100% 比例打印, 打印后实测黑框边长应为 7 cm"
    tw = draw.textlength(title, font=font)
    draw.text(((A4[0] - tw) // 2, 40), title, font=font, fill=(80, 80, 80))

    page.save("tags_A4.pdf", "PDF", resolution=DPI)
    print(f"已生成 tags_A4.pdf (A4, {DPI} dpi, {COLS*ROWS} 个标签, 每个 {TAG_MM} mm)")
    print("打印时请选择 100% / 实际大小, 不要使用'适合页面'缩放")


if __name__ == "__main__":
    main()
