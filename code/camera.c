/*
 * camera.c
 *
 *  Created on: 2024年11月5日
 *      Author: peril
 */
// X in range 188
// Y in range 120
#include "camera.h"
uint8 cameraProcessFlag=FALSE;
FPos tmp1[MAXX+MAXY],tmp2[MAXX+MAXY];
UPix THRES=0;                                           // 小于等于记为0，大于记为1
FPos borderLPts[2][MAXX+MAXY],borderRPts[2][MAXX+MAXY];
FPos trackPts[2][MAXX+MAXY];
FAng borderLAng[MAXX+MAXY],borderRAng[MAXX+MAXY];
UDPos lptsN,rptsN,tptsN;
IFX_ALIGN(4) UPix outImg[MAXY][MAXX];
IFX_ALIGN(4) UPix binaryImg[MT9V03X_H][MT9V03X_W];  // 二值化图像缓冲区（用于调试显示）
FAng genAngle=0;
TrackState trackState=TrackLeft;
UPos INV_PLOT[MT9V03X_H][MT9V03X_W][2];  // 逆透视变换表（待标定）

// #include "inv_perspective_data.h"  // 注释掉逆透视变换相关代码

void initCamera(){
    // 初始化逆透视变换表（使用标定数据）
    // initInvPerspectiveTable(INV_PLOT);  // 注释掉逆透视变换相关代码
    
    while(1){
        if(mt9v03x_init())
            gpio_toggle_level(LED1);                                            // 翻转 LED 引脚输出电平 控制 LED 亮灭 初始化出错这个灯会闪的很慢
        else break;
        system_delay_ms(100);                                                  // 闪灯表示异常
    }
    while(!mt9v03x_finish_flag);                        // 等待读取到图像
    THRES=getThres();                                   // 使用大津法计算阈值
    gpio_set_level(LED1,0);                             // 关闭LED1提示摄像头初始化完成
}
inline UPix getPixelOrigin(UPos x,UPos y){              // 从未逆透视变换图上，获取横坐标为 x ,纵坐标为 y 点处的图像，即获取 y 行第 x 个位置上的像素值
    // 添加边界检查，防止数组越界
    if(x >= MT9V03X_W) x = MT9V03X_W - 1;
    if(y >= MT9V03X_H) y = MT9V03X_H - 1;
    return mt9v03x_image[y][x];
}
// 注释掉逆透视变换相关的getPixel函数，改用getPixelOrigin
// inline UPix getPixel(UPos x,UPos y){                    // 从逆透视变换图上，获取横坐标为 x ,纵坐标为 y 点处的图像，即获取 y 行第 x 个位置上的像素值
//     // 添加边界检查，防止数组越界
//     if(x >= MAXX) x = MAXX - 1;
//     if(y >= MAXY) y = MAXY - 1;
//     UPos u=INV_PLOT[y][x][0],v=INV_PLOT[y][x][1];
//     // 对逆透视变换后的坐标进行边界检查
//     if(u >= MT9V03X_W) u = MT9V03X_W - 1;
//     if(v >= MT9V03X_H) v = MT9V03X_H - 1;
//     return getPixelOrigin(u,v);
// }
// 临时定义：使用原始图像，直接映射坐标（用于边线检测）
inline UPix getPixel(UPos x,UPos y){
    // 直接使用原始图像，将MAXX/MAXY映射到MT9V03X_W/MT9V03X_H
    UPos u = (x * MT9V03X_W) / MAXX;
    UPos v = (y * MT9V03X_H) / MAXY;
    return getPixelOrigin(u, v);
}
inline UPix getPixelWithCheck(UPos x,UPos y){           // 带边界检查的 getPixel
    if(x>250) x=0; else if(x>=MAXX) x=MAXX-1;
    if(y>250) y=0; else if(y>=MAXY) y=MAXY-1;
    // UPos u=INV_PLOT[y][x][0],v=INV_PLOT[y][x][1];  // 注释掉逆透视变换
    // return getPixelOrigin(u,v);
    // 直接使用原始图像，将MAXX/MAXY映射到MT9V03X_W/MT9V03X_H
    UPos u = (x * MT9V03X_W) / MAXX;
    UPos v = (y * MT9V03X_H) / MAXY;
    return getPixelOrigin(u, v);
}
inline uint8 pointIsValid(SPos x,SPos y){
    if(x>=MAXX||x<0||y>=MAXY||y<0) return FALSE;     // 本身超范围，直接返回假
    // if(INV_PLOT[y][x][0]<MAXX-1&&INV_PLOT[y][x][0]>0&&INV_PLOT[y][x][1]<MAXY-1&&INV_PLOT[y][x][1]>0) return TRUE;  // 注释掉逆透视变换检查
    // 直接检查映射后的坐标是否在原始图像范围内
    UPos u = (x * MT9V03X_W) / MAXX;
    UPos v = (y * MT9V03X_H) / MAXY;
    if(u < MT9V03X_W && u > 0 && v < MT9V03X_H && v > 0) return TRUE;
    return FALSE;
}
inline uint8 rectIsValid(SPos cx,SPos cy,SPos kernel){
    return pointIsValid(cx-kernel,cy-kernel)&&pointIsValid(cx+kernel,cy+kernel);
}
UPix getThres(){
    UDPos HistoGram[256]={0};                           // 灰度分布直方图
    
    // 1. 统计图像灰度直方图（使用原始图像，不使用逆透视变换）
    // for(UPos y=0; y<MAXY; y++){
    //     for(UPos x=0; x<MAXX; x++){
    //         HistoGram[getPixel(x, y)]++;
    //     }
    // }
    // 改用原始图像计算阈值
    extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];
    for(UPos y=0; y<MT9V03X_H; y++){
        for(UPos x=0; x<MT9V03X_W; x++){
            HistoGram[mt9v03x_image[y][x]]++;
        }
    }
    
    // 2. 使用大津法（Otsu's Method）计算最优阈值
    // 使用前缀和优化：快速计算N?、N?和灰度和
    uint32 total = MT9V03X_H * MT9V03X_W;  // 总像素数 M×N（使用原始图像尺寸）
    uint32 N1_prefix[256] = {0}; // 前缀和：N?[T] = 像素灰度 <= T 的像素个数（背景）
    uint32 sum1_prefix[256] = {0}; // 前缀和：背景像素灰度和（用于计算μ?）
    
    // 计算前缀和数组
    // 对于阈值T，背景包括灰度值 <= T 的所有像素
    N1_prefix[0] = HistoGram[0];
    sum1_prefix[0] = 0;  // 灰度0的灰度和为0
    for(int i = 1; i < 256; i++){
        // N?[T]：灰度值 <= T 的像素总数
        N1_prefix[i] = N1_prefix[i-1] + HistoGram[i];
        // 背景灰度和：灰度值 <= i-1 的像素灰度和
        sum1_prefix[i] = sum1_prefix[i-1] + (i-1) * HistoGram[i-1];
    }
    
    // 计算图像总灰度和（用于计算总平均灰度μ）
    uint32 sumTotal = 0;
    for(int i = 0; i < 256; i++){
        sumTotal += i * HistoGram[i];
    }
    
    // 3. 遍历所有可能的阈值T（0-255），找到使类间方差g最大的阈值
    double gMax = 0;      // 最大类间方差
    UPix thres = 0;       // 最优阈值
    
    for(int T = 0; T < 256; T++){
        // N?：背景像素数（像素灰度 <= T）
        uint32 n1 = N1_prefix[T];
        // N?：前景像素数（像素灰度 > T）
        uint32 n2 = total - n1;
        
        if(n1 == 0 || n2 == 0) continue;      // 避免除零错误
        
        // 计算权重：ω? = N? / (M×N), ω? = N? / (M×N)
        double w1 = (double)n1 / total;       // ω?
        double w2 = (double)n2 / total;       // ω?
        
        // 计算背景像素灰度和（灰度 <= T）
        uint32 sumB = sum1_prefix[T];         // 灰度 <= T-1 的灰度和
        sumB += T * HistoGram[T];             // 加上灰度T的像素贡献
        
        // 计算平均灰度：μ?（背景），μ?（前景）
        double mu1 = (double)sumB / n1;       // μ? = 背景平均灰度
        uint32 sumF = sumTotal - sumB;        // 前景像素灰度和（灰度 > T）
        double mu2 = (double)sumF / n2;       // μ? = 前景平均灰度
        
        // 使用等价公式计算类间方差：g = ω? × ω? × (μ? ? μ?)?
        double delta = mu1 - mu2;             // μ? - μ?
        double g = w1 * w2 * delta * delta;   // g = ω? × ω? × (μ? ? μ?)?
        
        // 更新最大类间方差和对应的阈值
        if(g > gMax){
            gMax = g;
            thres = (UPix)T;  // 显式转换，避免截断警告
        }
    }
    
    // 调试输出：显示计算的关键参数
    static uint32 callCount = 0;
    if((++callCount) % 10 == 0) {  // 每10次调用输出一次，避免输出过多
        uint32 n1_final = N1_prefix[thres];
        uint32 n2_final = total - n1_final;
        uint32 sumB_final = sum1_prefix[thres] + thres * HistoGram[thres];
        double mu1_final = (double)sumB_final / n1_final;
        uint32 sumF_final = sumTotal - sumB_final;
        double mu2_final = (double)sumF_final / n2_final;
        double w1_final = (double)n1_final / total;
        double w2_final = (double)n2_final / total;
        double g_final = w1_final * w2_final * (mu1_final - mu2_final) * (mu1_final - mu2_final);
        
        printf("Otsu: T=%d, N1=%lu, N2=%lu, w1=%.3f, w2=%.3f, mu1=%.1f, mu2=%.1f, g=%.1f\r\n", 
               thres, n1_final, n2_final, w1_final, w2_final, mu1_final, mu2_final, g_final);
    }
    
    return thres;
}
// 基于原始图像计算大津法阈值（用于单独测试大津法）
UPix getThresOrigin(){
    UDPos HistoGram[256]={0};                           // 灰度分布直方图
    
    // 1. 统计原始图像的灰度直方图
    extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];
    for(UPos y=0; y<MT9V03X_H; y++){
        for(UPos x=0; x<MT9V03X_W; x++){
            HistoGram[mt9v03x_image[y][x]]++;
        }
    }
    
    // 2. 使用大津法（Otsu's Method）计算最优阈值
    // 使用前缀和优化：快速计算N?、N?和灰度和
    uint32 total = MT9V03X_H * MT9V03X_W;  // 总像素数 M×N
    uint32 N1_prefix[256] = {0}; // 前缀和：N?[T] = 像素灰度 <= T 的像素个数（背景）
    uint32 sum1_prefix[256] = {0}; // 前缀和：背景像素灰度和（用于计算μ?）
    
    // 计算前缀和数组
    // 对于阈值T，背景包括灰度值 <= T 的所有像素
    N1_prefix[0] = HistoGram[0];
    sum1_prefix[0] = 0;  // 灰度0的灰度和为0
    for(int i = 1; i < 256; i++){
        // N?[T]：灰度值 <= T 的像素总数
        N1_prefix[i] = N1_prefix[i-1] + HistoGram[i];
        // 背景灰度和：灰度值 <= i-1 的像素灰度和
        sum1_prefix[i] = sum1_prefix[i-1] + (i-1) * HistoGram[i-1];
    }
    
    // 计算图像总灰度和（用于计算总平均灰度μ）
    uint32 sumTotal = 0;
    for(int i = 0; i < 256; i++){
        sumTotal += i * HistoGram[i];
    }
    
    // 3. 遍历所有可能的阈值T（0-255），找到使类间方差g最大的阈值
    double gMax = 0;      // 最大类间方差
    UPix thres = 0;       // 最优阈值
    
    for(int T = 0; T < 256; T++){
        // N?：背景像素数（像素灰度 <= T）
        uint32 n1 = N1_prefix[T];
        // N?：前景像素数（像素灰度 > T）
        uint32 n2 = total - n1;
        
        if(n1 == 0 || n2 == 0) continue;      // 避免除零错误
        
        // 计算权重：ω? = N? / (M×N), ω? = N? / (M×N)
        double w1 = (double)n1 / total;       // ω?
        double w2 = (double)n2 / total;       // ω?
        
        // 计算背景像素灰度和（灰度 <= T）
        uint32 sumB = sum1_prefix[T];         // 灰度 <= T-1 的灰度和
        sumB += T * HistoGram[T];             // 加上灰度T的像素贡献
        
        // 计算平均灰度：μ?（背景），μ?（前景）
        double mu1 = (double)sumB / n1;       // μ? = 背景平均灰度
        uint32 sumF = sumTotal - sumB;        // 前景像素灰度和（灰度 > T）
        double mu2 = (double)sumF / n2;       // μ? = 前景平均灰度
        
        // 使用等价公式计算类间方差：g = ω? × ω? × (μ? - μ?)?
        double delta = mu1 - mu2;             // μ? - μ?
        double g = w1 * w2 * delta * delta;   // g = ω? × ω? × (μ? - μ?)?
        
        // 更新最大类间方差和对应的阈值
        if(g > gMax){
            gMax = g;
            thres = (UPix)T;  // 显式转换，避免截断警告
        }
    }
    
    // 调试输出：显示计算的关键参数
    static uint32 callCount = 0;
    if((++callCount) % 10 == 0) {  // 每10次调用输出一次，避免输出过多
        uint32 n1_final = N1_prefix[thres];
        uint32 n2_final = total - n1_final;
        uint32 sumB_final = sum1_prefix[thres] + thres * HistoGram[thres];
        double mu1_final = (double)sumB_final / n1_final;
        uint32 sumF_final = sumTotal - sumB_final;
        double mu2_final = (double)sumF_final / n2_final;
        double w1_final = (double)n1_final / total;
        double w2_final = (double)n2_final / total;
        double g_final = w1_final * w2_final * (mu1_final - mu2_final) * (mu1_final - mu2_final);
        
        printf("Otsu(Origin): T=%d, N1=%lu, N2=%lu, w1=%.3f, w2=%.3f, mu1=%.1f, mu2=%.1f, g=%.1f\r\n", 
               thres, n1_final, n2_final, w1_final, w2_final, mu1_final, mu2_final, g_final);
    }
    
    return thres;
}

inline UPix updateThres(){return THRES=getThres();}
// 方向数组：用于迷宫法巡线
// 方向定义：0=上(0,-1), 1=右(1,0), 2=下(0,1), 3=左(-1,0)
static const SPos dirFront[4][2]={{0,-1},{1,0},{0,1},{-1,0}};           // {x,y} 前进方向
static const SPos dirFrontLeft[4][2]={{-1,-1},{1,-1},{1,1},{-1,1}};     // {x,y} 左前方
static const SPos dirFrontRight[4][2]={{1,-1},{1,1},{-1,1},{-1,-1}};    // {x,y} 右前方
#define clip(x,minn,maxn) ((x)<(minn)?(minn):((x)>(maxn)?(maxn):(x)))

// 计算局部二值化阈值（基于原始图像）
// 在点(u,v)周围HALF_KERNEL×HALF_KERNEL区域内计算阈值（直接在原始图像坐标上）
static UPix getLocalThreshold(UPos u, UPos v) {
    // 边界检查
    if(u >= MT9V03X_W || v >= MT9V03X_H) return THRES;
    
    // 计算局部区域的灰度直方图
    UDPos localHisto[256] = {0};
    int count = 0;
    
    for(int dy = -HALF_KERNEL; dy <= HALF_KERNEL; dy++) {
        for(int dx = -HALF_KERNEL; dx <= HALF_KERNEL; dx++) {
            int nx = (int)u + dx;
            int ny = (int)v + dy;
            
            if(nx >= 0 && nx < MT9V03X_W && ny >= 0 && ny < MT9V03X_H) {
                UPix pixel = getPixelOrigin((UPos)nx, (UPos)ny);
                localHisto[pixel]++;
                count++;
            }
        }
    }
    
    if(count == 0) return THRES;
    
    // 使用大津法计算局部阈值（简化版：使用均值）
    uint32 sum = 0;
    for(int i = 0; i < 256; i++) {
        sum += i * localHisto[i];
    }
    UPix mean = (UPix)(sum / count);
    
    // 使用均值减去CLIP_VALUE作为局部阈值
    UPix localThres = (mean > CLIP_VALUE) ? (mean - CLIP_VALUE) : 0;
    
    return localThres;
}

// 检查区域是否有效（用于巡线边界检查，在原始图像坐标上）
static uint8 regionIsValid(UPos u, UPos v, SPos kernel) {
    // 检查区域是否在图像范围内
    if(u < kernel || u >= MT9V03X_W - kernel) return FALSE;
    if(v < kernel || v >= MT9V03X_H - kernel) return FALSE;
    return TRUE;
}

void findBorderLineL(UPos x,UPos y){ // 寻左边
    #define setNewPoint borderLPts[0][lptsN]=x;borderLPts[1][lptsN]=y;lptsN++
    #define UDir uint8
    UDir nxt=0;  // 初始方向：向上(0,-1)
    UDir turn=0; 
    lptsN=0;  
    setNewPoint;
    
    while(lptsN<MAXX+MAXY && turn<4 && regionIsValid(x,y,2)){
        // 获得局部二值化阈值
        UPix localThreshold = getLocalThreshold(x, y);
        
        // 获取当前方向的前方和左前方像素坐标（在原始图像中）
        if(!pointIsValid(x, y)) break;
        // UPos u = INV_PLOT[y][x][0];  // 注释掉逆透视变换
        // UPos v = INV_PLOT[y][x][1];
        // 直接映射坐标
        UPos u = (x * MT9V03X_W) / MAXX;
        UPos v = (y * MT9V03X_H) / MAXY;
        
        // 计算前方坐标
        SPos frontX = (SPos)u + dirFront[nxt][0];
        SPos frontY = (SPos)v + dirFront[nxt][1];
        // 计算左前方坐标
        SPos frontLeftX = (SPos)u + dirFrontLeft[nxt][0];
        SPos frontLeftY = (SPos)v + dirFrontLeft[nxt][1];
        
        // 获取像素值（使用原始图像）
        UPix pixelFront = 255;  // 默认白色
        UPix pixelFrontLeft = 255;  // 默认白色
        
        if(frontX >= 0 && frontX < MT9V03X_W && frontY >= 0 && frontY < MT9V03X_H) {
            pixelFront = getPixelOrigin((UPos)frontX, (UPos)frontY);
        }
        if(frontLeftX >= 0 && frontLeftX < MT9V03X_W && frontLeftY >= 0 && frontLeftY < MT9V03X_H) {
            pixelFrontLeft = getPixelOrigin((UPos)frontLeftX, (UPos)frontLeftY);
        }
        
        // 迷宫法巡线
        if(pixelFront < localThreshold){  // 前面是黑的，原地右转
            nxt = (nxt + 1) % 4;
            turn++;
        } else if(pixelFrontLeft < localThreshold){  // 前面白，但左前方黑，扶墙直走
            // 在逆透视变换后的图像上按方向移动
            SPos newX = (SPos)x + dirFront[nxt][0];
            SPos newY = (SPos)y + dirFront[nxt][1];
            if(pointIsValid(newX, newY)) {
                x = (UPos)newX;
                y = (UPos)newY;
                setNewPoint;
                turn = 0;
            } else {
                break;
            }
        } else {  // 前面白，左前方白，拐过去看看（跳到左前方并左转）
            SPos newX = (SPos)x + dirFrontLeft[nxt][0];
            SPos newY = (SPos)y + dirFrontLeft[nxt][1];
            if(pointIsValid(newX, newY)) {
                x = (UPos)newX;
                y = (UPos)newY;
                nxt = (nxt + 3) % 4;  // 左转
                setNewPoint;
                turn = 0;
            } else {
                break;
            }
        }
    }
    #undef UDir
    #undef setNewPoint
}
void findBorderLineR(UPos x,UPos y){ // 寻右边
    #define setNewPoint borderRPts[0][rptsN]=x;borderRPts[1][rptsN]=y;rptsN++
    #define UDir uint8
    UDir nxt=0;  // 初始方向：向上(0,-1)
    UDir turn=0; 
    rptsN=0;  
    setNewPoint;
    
    while(rptsN<MAXX+MAXY && turn<4 && regionIsValid(x,y,2)){
        // 获得局部二值化阈值
        UPix localThreshold = getLocalThreshold(x, y);
        
        // 获取当前方向的前方和右前方像素坐标（在原始图像中）
        if(!pointIsValid(x, y)) break;
        // UPos u = INV_PLOT[y][x][0];  // 注释掉逆透视变换
        // UPos v = INV_PLOT[y][x][1];
        // 直接映射坐标
        UPos u = (x * MT9V03X_W) / MAXX;
        UPos v = (y * MT9V03X_H) / MAXY;
        
        // 计算前方坐标
        SPos frontX = (SPos)u + dirFront[nxt][0];
        SPos frontY = (SPos)v + dirFront[nxt][1];
        // 计算右前方坐标（右边线使用右前方）
        SPos frontRightX = (SPos)u + dirFrontRight[nxt][0];
        SPos frontRightY = (SPos)v + dirFrontRight[nxt][1];
        
        // 获取像素值（使用原始图像）
        UPix pixelFront = 255;  // 默认白色
        UPix pixelFrontRight = 255;  // 默认白色
        
        if(frontX >= 0 && frontX < MT9V03X_W && frontY >= 0 && frontY < MT9V03X_H) {
            pixelFront = getPixelOrigin((UPos)frontX, (UPos)frontY);
        }
        if(frontRightX >= 0 && frontRightX < MT9V03X_W && frontRightY >= 0 && frontRightY < MT9V03X_H) {
            pixelFrontRight = getPixelOrigin((UPos)frontRightX, (UPos)frontRightY);
        }
        
        // 迷宫法巡线（右边线对称处理：左边线右转，右边线左转）
        if(pixelFront < localThreshold){  // 前面是黑的，原地左转（与左边线相反）
            nxt = (nxt + 3) % 4;  // 左转
            turn++;
        } else if(pixelFrontRight < localThreshold){  // 前面白，但右前方黑，扶墙直走
            SPos newX = (SPos)x + dirFront[nxt][0];
            SPos newY = (SPos)y + dirFront[nxt][1];
            if(pointIsValid(newX, newY)) {
                x = (UPos)newX;
                y = (UPos)newY;
                setNewPoint;
                turn = 0;
            } else {
                break;
            }
        } else {  // 前面白，右前方白，拐过去看看（跳到右前方并右转）
            SPos newX = (SPos)x + dirFrontRight[nxt][0];
            SPos newY = (SPos)y + dirFrontRight[nxt][1];
            if(pointIsValid(newX, newY)) {
                x = (UPos)newX;
                y = (UPos)newY;
                nxt = (nxt + 1) % 4;  // 右转（与左边线相反）
                setNewPoint;
                turn = 0;
            } else {
                break;
            }
        }
    }
    #undef UDir
    #undef setNewPoint
}
void triFiltering(UDPos ptsN,FPos *borderPts){   // 对巡线点三角滤波
    // 可以用 TRI_HALF_KERNEL 定义半卷积核大小
    // <代码挖空自己补>
}
void resamplePoints(FPos *borderPts,UDPos *num){ // 在折线上根据 RESAMPLE_DIS 等距重采样
    // <代码挖空自己补>
}
void getTurningAngles(FPos *borderPts,FAng *borderAng,UDPos num){ // 获得转角
    // <代码挖空自己补>
    for(UDPos i = 0; i < num; i++) {
        borderAng[i] = 0.0; // 占位：初始化角度为0
    }
}
inline void findCorner(FAng *borderAng,UDPos num,uint8 dir){
    // 寻找角点
    uint8 LFound=FALSE,VFound=FALSE,isCurve=FALSE;
    // 遍历所有点，判断角点类型
    // <代码挖空自己补>
    // 记录角点类型
    rstInflectPoint(VFound,LFound,isCurve,dir);
}
void imageProcess(){
//    while(cameraProcessFlag==TRUE);
//    cameraProcessFlag=TRUE;
    // 从近处左右寻黑白跳变点
    UPos xl=MAXX/2-BEGIN_X,xr=MAXX/2+BEGIN_X,y0=BEGIN_Y;
    for(;xl>0;xl--)         if(getPixel(xl,y0)<=THRES) break;
    for(;xr<MAXX-1;xr++)    if(getPixel(xr,y0)<=THRES) break;
    lostStatus=0;
    // if(INV_PLOT[y0][xl][0]<LOSS_THRES) lostStatus|=1;  // 注释掉逆透视变换相关检查
    // if(INV_PLOT[y0][xr][0]>MAXX-1-LOSS_THRES) lostStatus|=2;
    // 直接使用原始图像坐标检查
    UPos uxl = (xl * MT9V03X_W) / MAXX;
    UPos uxr = (xr * MT9V03X_W) / MAXX;
    if(uxl < LOSS_THRES) lostStatus|=1;
    if(uxr > MT9V03X_W - 1 - LOSS_THRES) lostStatus|=2;
    if(lostStatus!=3&&curState==GoCrossMid){
        curState=GoCrossAfter;
    }
    switch(lostStatus){
        case 1: // 左边丢失
            trackState=TrackRight; break;
        case 2: // 右边丢失
            trackState=TrackLeft; break;
        case 3: // 左右丢失
            if(curState==GoCross){
                curState=GoCrossMid;
            }
            break;
        default: break;
    }
    if(curState==GoCrossMid||(curState==GoCross&&genAngle>1e-8)){ // 巡远线
        int xMid; y0 = BEGIN_FAR_Y;
        if(curState==GoCross&&(genAngle<3*PI/5 && genAngle>2*PI/5)){
            xMid=(MAXX/2)+(BEGIN_FAR_Y-BEGIN_Y)/tan(genAngle);
        }else{
            xMid=MAXX/2;
        }
        if(getPixel((UPos)xMid,y0)<=THRES){
            for(int i=1;xMid-i-1>=0 && xMid+i+1<MAXX;i+=2){
                if(getPixel((UPos)xMid-i,y0)>THRES){
                    xMid=xMid-i-1; break;
                }else if(getPixel((UPos)xMid+i,y0)>THRES){
                    xMid=xMid+i+1; break;
                }
            }
        }
        xl=xMid-BEGIN_X; xr=xMid+BEGIN_X;
        for(;xl>0;xl--)     if(getPixel(xl,y0)<=THRES) break;
        for(;xr<MAXX-1;xr++)if(getPixel(xr,y0)<=THRES) break;
        // if(((INV_PLOT[y0][xl][0]<LOSS_THRES&&INV_PLOT[y0][xr][0]>MAXX-1-LOSS_THRES) || ((xr-xl)>48 && (genAngle<2*PI/5 || genAngle>3*PI/5)) ) && curState==GoCross){  // 注释掉逆透视变换相关检查
        UPos uxl_far = (xl * MT9V03X_W) / MAXX;
        UPos uxr_far = (xr * MT9V03X_W) / MAXX;
        if(((uxl_far<LOSS_THRES&&uxr_far>MT9V03X_W-1-LOSS_THRES) || ((xr-xl)>48 && (genAngle<2*PI/5 || genAngle>3*PI/5)) ) && curState==GoCross){
            xl=0;xr=MAXX; lptsN=rptsN=tptsN=0;
            rstInflectPoint(FALSE,FALSE,FALSE,0);
            rstInflectPoint(FALSE,FALSE,FALSE,1);
            return;
        }
    }
    // 迷宫法自适应寻边线
    findBorderLineL(xl+2,y0);
    findBorderLineR(xr-2,y0);
    // 三角滤波1
    triFiltering(lptsN,borderLPts[0]);
    triFiltering(lptsN,borderLPts[1]);
    triFiltering(rptsN,borderRPts[0]);
    triFiltering(rptsN,borderRPts[1]);
    // 边线等距采样
    resamplePoints(borderLPts[0],&lptsN);
    resamplePoints(borderRPts[0],&rptsN);
    // 边线获取转角
    getTurningAngles(borderLPts[0],borderLAng,lptsN);
    getTurningAngles(borderRPts[0],borderRAng,rptsN);
    // 检查角点并写入
    clearInflectPoint();
    findCorner(borderLAng,lptsN,0);
    findCorner(borderRAng,rptsN,1);
//    cameraProcessFlag=FALSE;
    if(curState==GoCrossAfter){
        if(lptsN<3&&rptsN<3) curState=GoCrossMid;
    }
    // 检查斑马线
    // <代码挖空自己补>
    if(0){ // <代码挖空自己补>
        curState=StopCar;
    }
}

void getTrackMethod(void){
    // 这里你可能用到 getTrackLineViaPointAndAngle 函数或者 getTrackLine 函数，思考一下使用场景呗
    if(curState==GoCross&&(0)){ // <代码挖空自己补> 大概什么严重挫折/qwq
        genAngle = 0.0; // <代码挖空自己补> 算一下 genAngle 吧
        if(0) // <代码挖空自己补>
            getTrackLineViaPointAndAngle(genAngle,0,0);
        else getTrackLine();
    }else if(curState==GoCircle&&(circleState==CircleRunPre)){
        if(circleDir==RightCircle)
            getTrackLineViaPointAndAngle(0.0,0,0); // 参数自己定
        else getTrackLineViaPointAndAngle(0.0,0,0); // 参数自己定
    }else if(curState==GoCircle&&(circleState==CircleOutPre||(circleState==CircleOutFound&&(
            (circleDir==RightCircle&&(VId[0]<10||(!lptVFound())))||
            (circleDir==LeftCircle&&(VId[1]<10||(!rptVFound())))
        )))){
        if(circleDir==RightCircle) getTrackLineViaPointAndAngle(0.0,0,0);
        else getTrackLineViaPointAndAngle(0.0,0,0);
    }else{
        getTrackLine();
    }
}
void getTrackLine(){
    UDPos num=(trackState==TrackLeft?lptsN:rptsN);
    FPos *borderPts=trackState==TrackLeft?borderLPts[0]:borderRPts[0]; tptsN=num;
    // 偏移边线到中线去吧
    // <代码挖空自己补>
    for(UDPos i = 0; i < num && i < MAXX+MAXY; i++) {
        trackPts[0][i] = borderPts[2*i];     // 占位：直接复制
        trackPts[1][i] = borderPts[2*i+1];   // 占位：直接复制
    }
}
void getTrackLineViaPointAndAngle(FPos angle,FPos x0,FPos y0){ // angle 弧度输入， .__为0; ! 为 pi/2 ; __. 为pi
    if(x0<1e-10||y0<1e-10){ // x0,y0置0时，自动获取巡线起点
        if((trackState==TrackLeft||(lostStatus&2)!=0)&&(lostStatus&1)==0){
            x0=borderLPts[0][0]+TRACK_DIS;
            y0=borderLPts[1][0];
        }else if((lostStatus&2)==0){
            x0=borderRPts[0][0]-TRACK_DIS;
            y0=borderRPts[1][0];
        }else{
            x0=MAXX/2;
            y0=MAXY;
        }
    }
    tptsN=(MAXX+MAXY)/RESAMPLE_DIS;
    for(UDPos i=0;i<tptsN;i++){
        trackPts[0][i]=x0+i*cos(angle)*RESAMPLE_DIS;
        trackPts[1][i]=y0-i*sin(angle)*RESAMPLE_DIS;
    }
}
uint8* genOutput(){ // 调试的时候，可以用它生成一幅标记左右点的图像
//    while(cameraProcessFlag==TRUE);
//    cameraProcessFlag=TRUE;
    for(UPos y=0;y<MAXY;y++) for(UPos x=0;x<MAXX;x++){
        outImg[y][x]=getPixel(x,y);
    }
    for(int i=0;i<lptsN;i++){
        outImg[(int)clip(borderLPts[1][i]  ,0,MAXY-1)][(int)clip(borderLPts[0][i]  ,0,MAXX-1)]=255;
        outImg[(int)clip(borderLPts[1][i]-1,0,MAXY-1)][(int)clip(borderLPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(borderLPts[1][i]+1,0,MAXY-1)][(int)clip(borderLPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(borderLPts[1][i]  ,0,MAXY-1)][(int)clip(borderLPts[0][i]-1,0,MAXX-1)]=0;
        outImg[(int)clip(borderLPts[1][i]  ,0,MAXY-1)][(int)clip(borderLPts[0][i]+1,0,MAXX-1)]=0;
    }
    for(int i=0;i<rptsN;i++){
        outImg[(int)clip(borderRPts[1][i]  ,0,MAXY-1)][(int)clip(borderRPts[0][i]  ,0,MAXX-1)]=255;
        outImg[(int)clip(borderRPts[1][i]-1,0,MAXY-1)][(int)clip(borderRPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(borderRPts[1][i]+1,0,MAXY-1)][(int)clip(borderRPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(borderRPts[1][i]  ,0,MAXY-1)][(int)clip(borderRPts[0][i]-1,0,MAXX-1)]=0;
        outImg[(int)clip(borderRPts[1][i]  ,0,MAXY-1)][(int)clip(borderRPts[0][i]+1,0,MAXX-1)]=0;
    }
    for(int i=0;i<tptsN;i++){
        outImg[(int)clip(trackPts[1][i]  ,0,MAXY-1)][(int)clip(trackPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(trackPts[1][i]-1,0,MAXY-1)][(int)clip(trackPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(trackPts[1][i]+1,0,MAXY-1)][(int)clip(trackPts[0][i]  ,0,MAXX-1)]=0;
        outImg[(int)clip(trackPts[1][i]  ,0,MAXY-1)][(int)clip(trackPts[0][i]-1,0,MAXX-1)]=0;
        outImg[(int)clip(trackPts[1][i]  ,0,MAXY-1)][(int)clip(trackPts[0][i]+1,0,MAXX-1)]=0;
    }
    for(int i=0;i<lptsN;i++) printf("%lf ",borderLAng[i]*180/PI); printf("END\n");
    for(int i=0;i<rptsN;i++) printf("%lf ",borderRAng[i]*180/PI); printf("END\n");
    cameraProcessFlag=FALSE;
    return (uint8*)outImg;
}
uint8 lGoesOut(){   // 判断左侧线走着走着就出界了
    if((lostStatus&1)!=0) return TRUE;
    // if(INV_PLOT[(int)borderLPts[1][lptsN-1]][(int)borderLPts[0][lptsN-1]][0]<3) return TRUE;  // 注释掉逆透视变换相关检查
    UPos u = ((int)borderLPts[0][lptsN-1] * MT9V03X_W) / MAXX;
    if(u < 3) return TRUE;
    if(borderLPts[0][lptsN-1]<=1.0*MAXX/4) return TRUE;
    return FALSE;
}
uint8 rGoesOut(){   // 同理
    if((lostStatus&2)!=0) return TRUE;
    // if(INV_PLOT[(int)borderRPts[1][rptsN-1]][(int)borderRPts[0][rptsN-1]][0]>MAXX-1-3) return TRUE;  // 注释掉逆透视变换相关检查
    UPos u = ((int)borderRPts[0][rptsN-1] * MT9V03X_W) / MAXX;
    if(u > MT9V03X_W - 1 - 3) return TRUE;
    if(borderRPts[0][rptsN-1]>=3.0*MAXX/4) return TRUE;
    return FALSE;
}
// 生成二值化图像到binaryImg缓冲区（用于调试显示）
void genBinaryImage(void){
    // 对原始图像进行二值化（不使用逆透视变换）
    // 使用基于原始图像的大津法阈值
    extern uint8 mt9v03x_image[MT9V03X_H][MT9V03X_W];
    UPix thresOrigin = getThresOrigin();  // 基于原始图像计算阈值
    
    for(UPos y = 0; y < MT9V03X_H; y++) {
        for(UPos x = 0; x < MT9V03X_W; x++) {
            // 直接获取原始图像的像素值
            UPix pixelValue = mt9v03x_image[y][x];
            // 使用基于原始图像的阈值进行二值化
            if(pixelValue > thresOrigin) {
                binaryImg[y][x] = 255; // 白色
            } else {
                binaryImg[y][x] = 0;   // 黑色
            }
        }
    }
}

// 生成逆透视变换后的二值化图像到outImg缓冲区（用于调试显示）
void genBinaryImageIPT(void){
    // 对逆透视变换后的图像进行二值化
    // 使用基于逆透视变换后图像的大津法阈值（getThres()）
    for(UPos y = 0; y < MAXY; y++) {
        for(UPos x = 0; x < MAXX; x++) {
            // 使用getPixel获取逆透视变换后的像素值
            UPix pixelValue = getPixel(x, y);
            // 使用基于逆透视变换后图像的阈值进行二值化（THRES由getThres()更新）
            if(pixelValue > THRES) {
                outImg[y][x] = 255; // 白色
            } else {
                outImg[y][x] = 0;   // 黑色
            }
        }
    }
}
