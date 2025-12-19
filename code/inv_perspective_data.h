/*
 * inv_perspective_data.h
 * 逆透视变换表头文件
 */

#ifndef CODE_INV_PERSPECTIVE_DATA_H_
#define CODE_INV_PERSPECTIVE_DATA_H_

#include "camera.h"

// 初始化逆透视变换表
// 参数：inv_plot - 逆透视变换表数组（与INV_PLOT对应）
void initInvPerspectiveTable(UPos inv_plot[MT9V03X_H][MT9V03X_W][2]);

#endif /* CODE_INV_PERSPECTIVE_DATA_H_ */

