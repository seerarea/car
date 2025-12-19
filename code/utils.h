// 不明所以的一个模块，当时为了调试显示左右车道线用过的，可以去掉
#ifndef CODE_UTILS_H
#define CODE_UTILS_H

#include "buzzer.h"
#include "camera.h"
#include "status.h"
#include "control.h"
#include "motor.h"
#include "zf_common_headfile.h"

void color(uint16 x,uint16 y,const uint16 color); // 给图像上某个点染色
void displayCameraImage(uint8 displayMode); // 在屏幕上显示摄像头图像
// 参数：displayMode - 0显示原始图像，1显示处理后的图像（带标记），2显示二值化图像
void testScreen(void); // 测试屏幕是否正常工作
void displayTestPattern(void); // 显示测试图像，用于验证显示功能

#endif