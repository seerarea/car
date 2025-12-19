#!/usr/bin/env python
# -*- coding: utf-8 -*-
import cv2
import numpy as np
# from PIL import Image  # 已注释，不需要测试图片功能


def clip(a, lo, hi):
    a = round(a)
    if a < lo:
        return lo
    elif a > hi:
        return hi
    else:
        return a


# All points are in format [cols, rows]
# 鎸夋浣嶇疆濉啓4鐐瑰潗鏍?
# A  D
# B  C
pt_A = [60, 45]    # 左上角
pt_B = [20, 90]   # 左下角
pt_C = [180, 90]  # 右下角
pt_D = [135, 45]   # 右上角

# 閫夊彇杞崲鍚庣煩褰㈢殑闀垮鍍忕礌锛屼负浜嗚1cm=1px锛屽彲浠ラ�?43
maxWidth, maxHeight = 188, 120  # 改为与输出图像尺寸一致，避免严重拉伸

input_pts = np.float32([pt_A, pt_B, pt_C, pt_D])
output_pts = np.float32([[0, 0],
                         [0, maxHeight - 1],
                         [maxWidth - 1, maxHeight - 1],
                         [maxWidth - 1, 0]])

# 璁＄畻鍙樻崲鐭╅樀 M
M = cv2.getPerspectiveTransform(input_pts, output_pts) # 寰楀埌閫忚鍙樻崲鐭╅樀
# print(M)
M = np.linalg.inv(M) # 寰楀埌閫嗛�忚鍙樻崲鐭╅樀
print(M)

# 璇诲叆鍥剧墖（已注释，不需要测试图片）
# img = Image.open("crossrun.BMP").convert("L")
# pix = img.load()

outsize_x, outsize_y =188, 120  # 杈撳嚭鐨勫儚绱犲ぇ灏?
offset_x, offset_y = 0, 0  # 从左上角开始，避免右下角黑区  # 鏀瑰彉鍗佸瓧璺彛姝ｆ柟褰㈠湪鍥惧儚鍐呯殑浣嶇疆锛堝崄瀛楀乏涓婅鐩稿浜庡師鐐癸級

# 寰楀埌鐭╅樀
data3 = [[[0, 0] for i in range(outsize_x)] for j in range(outsize_y)]
for y in range(outsize_y):
    for x in range(outsize_x):
        p = np.dot(M, [x-offset_x, y-offset_y, 1])
        p[0] = p[0] / p[2]
        p[1] = p[1] / p[2]
        data3[y][x] = [clip(p[0], 0, outsize_x - 1), clip(p[1], 0, outsize_y - 1)]

# 杈撳嚭鐭╅樀
with open("out_matrix.txt", "w+", encoding='utf-8') as f:
    f.write("{\n")
    for y in range(outsize_y):
        f.write("{")
        for x in range(outsize_x):
            f.write("{{{0},{1}}},".format(data3[y][x][0], data3[y][x][1]))
        f.write("},\n")
    f.write("}")

# 灞曠ず鏁堟灉（已注释，不需要测试图片）
# img2 = Image.new("L", (outsize_x, outsize_y))
# pix2 = img2.load()
# for y in range(outsize_y):
#     for x in range(outsize_x):
#         pix2[x,y] = pix[data3[y][x][0],data3[y][x][1]]
# img2.show()
