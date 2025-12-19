/*
 * inv_perspective_data.c
 * 逆透视变换表数据
 * 此文件由 获得逆透视变换表方案.py 自动生成
 * 请勿手动修改
 */

#include "camera.h"

// 逆透视变换表数据
// 格式：INV_PLOT_DATA[y][x][0] = 原始图像中的x坐标(u)
//      INV_PLOT_DATA[y][x][1] = 原始图像中的y坐标(v)
// 尺寸：120行 × 188列 × 2
// 注意：out_matrix.txt 已经包含了完整的大括号，直接包含即可
static const UPos INV_PLOT_DATA[MT9V03X_H][MT9V03X_W][2] = 
#include "out_matrix.txt"
;

// 初始化逆透视变换表的函数
void initInvPerspectiveTable(UPos inv_plot[MT9V03X_H][MT9V03X_W][2]) {
    for(int y = 0; y < MT9V03X_H; y++) {
        for(int x = 0; x < MT9V03X_W; x++) {
            inv_plot[y][x][0] = INV_PLOT_DATA[y][x][0];
            inv_plot[y][x][1] = INV_PLOT_DATA[y][x][1];
        }
    }
}

