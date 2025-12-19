/*
 * inv_perspective_data.c
 * 逆透视变换表数据
 * 此文件由 获得逆透视变换表方案.py 自动生成
 * 请勿手动修改
 */

#include "camera.h"

// 逆透视变换表数据（直接放在Flash中，不占用RAM）
// 格式：INV_PLOT_DATA[y][x][0] = 原始图像中的x坐标(u)
//      INV_PLOT_DATA[y][x][1] = 原始图像中的y坐标(v)
// 尺寸：120行 × 188列 × 2
// 注意：out_matrix.txt 已经包含了完整的大括号，直接包含即可
// 改为全局const，直接使用，不复制到RAM
const UPos INV_PLOT_DATA[MT9V03X_H][MT9V03X_W][2] = 
#include "out_matrix.txt"
;

// 初始化逆透视变换表的函数（已废弃，直接使用INV_PLOT_DATA）
// 保留此函数以保持接口兼容性，但不再复制数据
void initInvPerspectiveTable(UPos inv_plot[MT9V03X_H][MT9V03X_W][2]) {
    // 不再复制数据，直接使用INV_PLOT_DATA（在Flash中）
    // 如果需要修改数据，可以在这里进行，但通常不需要
    (void)inv_plot;  // 避免未使用参数警告
}

