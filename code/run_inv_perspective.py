#!/usr/bin/env python
# -*- coding: utf-8 -*-
import cv2
import numpy as np

def clip(a, lo, hi):
    a = round(a)
    if a < lo:
        return lo
    elif a > hi:
        return hi
    else:
        return a

# All points are in format [cols, rows]
# Fill 4 corner points here
# A  D
# B  C
pt_A = [68, 14]
pt_B = [39, 69]
pt_C = [135, 69]
pt_D = [107, 14]

# Output rectangle size, should match output image size (188x120)
# If FOV is too small, you can increase this value, e.g. 200x150
maxWidth, maxHeight = 188, 120

input_pts = np.float32([pt_A, pt_B, pt_C, pt_D])
output_pts = np.float32([[0, 0],
                         [0, maxHeight - 1],
                         [maxWidth - 1, maxHeight - 1],
                         [maxWidth - 1, 0]])

# Calculate transformation matrix M
M = cv2.getPerspectiveTransform(input_pts, output_pts) # Get perspective transform matrix
# print(M)
M = np.linalg.inv(M) # Get inverse perspective transform matrix
print("Inverse Perspective Transform Matrix:")
print(M)
print()

outsize_x, outsize_y = 188, 120  # Output pixel size
# Offset: If maxWidth/maxHeight matches outsize, offset should be 0 or centered
# If FOV is too small, try reducing offset (even set to 0,0)
offset_x, offset_y = 0, 0  # Start from top-left corner

# Generate matrix
data3 = [[[0, 0] for i in range(outsize_x)] for j in range(outsize_y)]
for y in range(outsize_y):
    for x in range(outsize_x):
        p = np.dot(M, [x-offset_x, y-offset_y, 1])
        p[0] = p[0] / p[2]
        p[1] = p[1] / p[2]
        data3[y][x] = [clip(p[0], 0, outsize_x - 1), clip(p[1], 0, outsize_y - 1)]

# Output matrix
print("Generating out_matrix.txt file...")
with open("out_matrix.txt", "w+", encoding='utf-8') as f:
    f.write("{\n")
    for y in range(outsize_y):
        f.write("{")
        for x in range(outsize_x):
            f.write("{{{0},{1}}},".format(data3[y][x][0], data3[y][x][1]))
        f.write("},\n")
    f.write("}")

print("Done! Inverse perspective transform table saved to out_matrix.txt")
print("File size: 188 x 120 x 2 = 45120 coordinate pairs")
