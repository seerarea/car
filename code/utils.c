#include "utils.h"

void color(uint16 x,uint16 y,const uint16 color){
    if(x<=0) x=1; if(x>=ips114_width_max-1) x=ips114_width_max-2;
    if(y<=0) y=1; if(y>=ips114_height_max-1) y=ips114_height_max-2;
    ips114_draw_point(x,y,color);
    ips114_draw_point(x-1,y,color);
    ips114_draw_point(x+1,y,color);
    ips114_draw_point(x,y-1,color);
    ips114_draw_point(x,y+1,color);
}

// 在屏幕上显示摄像头图像
// 可以选择显示原始图像、处理后的图像（带标记）或二值化图像
// 参数：displayMode - 0显示原始图像，1显示处理后的图像（带左右边线标记），2显示二值化图像
void displayCameraImage(uint8 displayMode){
#ifdef USE_IPS114_SCREEN
    if(displayMode == 1) {
        // 显示处理后的图像（带左右边线标记）
        genOutput(); // 生成处理后的图像到outImg
        ips114_show_gray_image(0, 0, (uint8*)outImg, MAXX, MAXY, ips114_width_max, ips114_height_max, 0);
    } else if(displayMode == 2) {
        // 显示二值化图像
        genBinaryImage(); // 生成二值化图像到binaryImg
        // 使用二值化图像显示函数，阈值设为128（实际二值化已经完成）
        ips114_show_binary_image(0, 0, (uint8*)binaryImg, MT9V03X_W, MT9V03X_H, ips114_width_max, ips114_height_max);
    } else {
        // 显示原始摄像头图像（灰度图）
        // 参考例程的实现方式
        extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];
        
        // 例程中使用的是 mt9v03x_image 而不是 mt9v03x_image[0]
        // 注意：ips114_displayimage03x 是一个宏定义，会自动处理数组指针
        ips114_displayimage03x((const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H);
    }
#endif
}

// 测试屏幕是否正常工作
void testScreen(void){
#ifdef USE_IPS114_SCREEN
    // 清屏
    ips114_clear();
    
    // 绘制一些测试图形
    // 画一个白色边框
    for(uint16 x = 0; x < ips114_width_max; x++) {
        ips114_draw_point(x, 0, RGB565_WHITE);
        ips114_draw_point(x, ips114_height_max-1, RGB565_WHITE);
    }
    for(uint16 y = 0; y < ips114_height_max; y++) {
        ips114_draw_point(0, y, RGB565_WHITE);
        ips114_draw_point(ips114_width_max-1, y, RGB565_WHITE);
    }
    
    // 画一条对角线
    for(uint16 i = 0; i < ips114_width_max && i < ips114_height_max; i++) {
        ips114_draw_point(i, i, RGB565_RED);
    }
    
    // 显示一些文字
    ips114_show_string(10, 10, "Screen Test");
    ips114_show_string(10, 30, "IPS114 OK");
#endif
}

// 显示测试图像，用于验证显示功能是否正常
void displayTestPattern(void){
#ifdef USE_IPS114_SCREEN
    // 生成一个简单的测试图像（渐变灰度图）
    static uint8 testImg[MT9V03X_H][MT9V03X_W];
    static uint8 patternGenerated = 0;
    
    if(!patternGenerated) {
        // 生成测试图案：从左到右，从上到下渐变
        for(int y = 0; y < MT9V03X_H; y++) {
            for(int x = 0; x < MT9V03X_W; x++) {
                // 生成渐变：水平方向亮度变化
                testImg[y][x] = (x * 255) / MT9V03X_W;
            }
        }
        patternGenerated = 1;
    }
    
    // 显示测试图像
    ips114_show_gray_image(0, 0, (uint8*)testImg, MT9V03X_W, MT9V03X_H, ips114_width_max, ips114_height_max, 0);
#endif
}