#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
验证逆透视变换角点坐标的合理性
"""

# 您填入的角点坐标
pt_A = [68, 14]   # 左上角 [列, 行]
pt_B = [39, 69]   # 左下角 [列, 行]
pt_C = [135, 69]  # 右下角 [列, 行]
pt_D = [107, 14]  # 右上角 [列, 行]

# 图像尺寸
IMG_WIDTH = 188
IMG_HEIGHT = 120

print("=" * 60)
print("角点坐标验证")
print("=" * 60)

# 1. 检查坐标范围
print("\n1. 坐标范围检查：")
print(f"   图像尺寸: {IMG_WIDTH} × {IMG_HEIGHT}")
print(f"   x范围: 0-{IMG_WIDTH-1}, y范围: 0-{IMG_HEIGHT-1}")

all_valid = True
for name, pt in [("A", pt_A), ("B", pt_B), ("C", pt_C), ("D", pt_D)]:
    x, y = pt
    valid = (0 <= x < IMG_WIDTH) and (0 <= y < IMG_HEIGHT)
    status = "?" if valid else "?"
    print(f"   pt_{name} = [{x:3d}, {y:3d}] {status}", end="")
    if not valid:
        print(f" (超出范围!)")
        all_valid = False
    else:
        print()

# 2. 检查点的位置关系
print("\n2. 点的位置关系检查：")
print(f"   左上角 A: [{pt_A[0]:3d}, {pt_A[1]:3d}]")
print(f"   左下角 B: [{pt_B[0]:3d}, {pt_B[1]:3d}]")
print(f"   右下角 C: [{pt_C[0]:3d}, {pt_C[1]:3d}]")
print(f"   右上角 D: [{pt_D[0]:3d}, {pt_D[1]:3d}]")

# 检查上边两点y坐标是否相近
top_y_diff = abs(pt_A[1] - pt_D[1])
print(f"\n   上边两点y坐标差: {top_y_diff} (应该相近，理想为0)")
if top_y_diff > 5:
    print(f"   ? 警告: 上边两点y坐标相差较大，可能不是水平线")

# 检查下边两点y坐标是否相近
bottom_y_diff = abs(pt_B[1] - pt_C[1])
print(f"   下边两点y坐标差: {bottom_y_diff} (应该相近，理想为0)")
if bottom_y_diff > 5:
    print(f"   ? 警告: 下边两点y坐标相差较大，可能不是水平线")

# 检查左边两点x坐标关系
left_x_diff = pt_A[0] - pt_B[0]
print(f"\n   左边两点x坐标关系: A.x({pt_A[0]}) - B.x({pt_B[0]}) = {left_x_diff}")
if left_x_diff > 0:
    print(f"   ? 正常: 左上角在右下角右侧，符合透视变形（近大远小）")
else:
    print(f"   ? 注意: 左上角在左下角左侧，可能不符合预期")

# 检查右边两点x坐标关系
right_x_diff = pt_D[0] - pt_C[0]
print(f"   右边两点x坐标关系: D.x({pt_D[0]}) - C.x({pt_C[0]}) = {right_x_diff}")
if right_x_diff < 0:
    print(f"   ? 正常: 右上角在右下角左侧，符合透视变形（近大远小）")
else:
    print(f"   ? 注意: 右上角在右下角右侧，可能不符合预期")

# 3. 计算四边形的基本信息
print("\n3. 四边形信息：")
width_top = abs(pt_D[0] - pt_A[0])  # 上边宽度
width_bottom = abs(pt_C[0] - pt_B[0])  # 下边宽度
height_left = abs(pt_B[1] - pt_A[1])  # 左边高度
height_right = abs(pt_C[1] - pt_D[1])  # 右边高度

print(f"   上边宽度: {width_top} 像素")
print(f"   下边宽度: {width_bottom} 像素")
print(f"   左边高度: {height_left} 像素")
print(f"   右边高度: {height_right} 像素")

# 检查是否是梯形（透视变形的典型特征）
if width_top != width_bottom:
    print(f"   ? 这是梯形（上边{width_top}，下边{width_bottom}），符合透视变形特征")
else:
    print(f"   ? 这是矩形（上下边等宽），可能没有透视变形")

# 4. 检查点是否构成合理的四边形
print("\n4. 四边形合理性检查：")
# 检查是否交叉（不应该交叉）
# 简单检查：左上角应该在右上角左侧，左下角应该在右下角左侧
if pt_A[0] < pt_D[0] and pt_B[0] < pt_C[0]:
    print("   ? 点的左右关系正确")
else:
    print("   ? 点的左右关系可能有问题")

# 检查：上边应该在下边上方
if pt_A[1] < pt_B[1] and pt_D[1] < pt_C[1]:
    print("   ? 点的上下关系正确")
else:
    print("   ? 点的上下关系可能有问题")

# 5. 总结
print("\n" + "=" * 60)
print("总结：")
if all_valid and top_y_diff <= 5 and bottom_y_diff <= 5:
    print("   ? 坐标看起来合理！")
    print("   ? 所有坐标都在有效范围内")
    print("   ? 点的位置关系符合透视变形特征")
    print("\n   建议：可以运行脚本生成逆透视变换表")
else:
    print("   ? 发现一些问题，请检查：")
    if not all_valid:
        print("      - 有坐标超出图像范围")
    if top_y_diff > 5 or bottom_y_diff > 5:
        print("      - 上下边的点y坐标相差较大")
print("=" * 60)

