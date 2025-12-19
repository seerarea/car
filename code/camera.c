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
// 不再在RAM中存储INV_PLOT，直接使用Flash中的INV_PLOT_DATA
// UPos INV_PLOT[MT9V03X_H][MT9V03X_W][2];  // 已移除，节省45KB RAM

#include "inv_perspective_data.h"  // 恢复逆透视变换相关代码

// 定义宏，方便使用（直接指向Flash中的数据）
#define INV_PLOT INV_PLOT_DATA

void initCamera(){
    // 不再需要初始化逆透视变换表，直接使用Flash中的INV_PLOT_DATA
    // initInvPerspectiveTable(INV_PLOT);  // 已移除，节省RAM
    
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
// 恢复逆透视变换的getPixel函数，在逆透视变换后的图像上进行边线检测
inline UPix getPixel(UPos x,UPos y){                    // 从逆透视变换图上，获取横坐标为 x ,纵坐标为 y 点处的图像
    // 添加边界检查，防止数组越界
    if(x >= MAXX) x = MAXX - 1;
    if(y >= MAXY) y = MAXY - 1;
    UPos u=INV_PLOT[y][x][0],v=INV_PLOT[y][x][1];
    // 对逆透视变换后的坐标进行边界检查
    if(u >= MT9V03X_W) u = MT9V03X_W - 1;
    if(v >= MT9V03X_H) v = MT9V03X_H - 1;
    return getPixelOrigin(u,v);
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
    // 检查逆透视变换后的坐标对应的原始图像坐标是否有效
    if(INV_PLOT[y][x][0]<MT9V03X_W-1&&INV_PLOT[y][x][0]>0&&INV_PLOT[y][x][1]<MT9V03X_H-1&&INV_PLOT[y][x][1]>0) return TRUE;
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

// 检查区域是否有效（用于巡线边界检查，在逆透视变换后的图像坐标上）
static uint8 regionIsValidIPT(UPos x, UPos y, SPos kernel) {
    // 检查区域是否在逆透视变换后的图像范围内
    if(x < kernel || x >= MAXX - kernel) return FALSE;
    if(y < kernel || y >= MAXY - kernel) return FALSE;
    // 还需要检查对应的原始图像坐标是否有效
    if(!pointIsValid(x, y)) return FALSE;
    return TRUE;
}

void findBorderLineL(UPos x,UPos y){ // 寻左边
    // 直接在逆透视变换后的图像上进行边线检测，避免坐标转换误差
    // x, y 是逆透视变换后的坐标
    
    #define setNewPoint borderLPts[0][lptsN]=x;borderLPts[1][lptsN]=y;lptsN++
    #define UDir uint8
    UDir nxt=0;  // 初始方向：向上(0,-1)
    UDir turn=0; 
    lptsN=0;  
    setNewPoint;
    
    while(lptsN<MAXX+MAXY && turn<4 && regionIsValidIPT(x,y,2)){
        // 获得局部二值化阈值（在逆透视变换后的图像上）
        // 需要将IPT坐标转换为原始图像坐标来计算阈值
        UPos u = INV_PLOT[y][x][0];
        UPos v = INV_PLOT[y][x][1];
        UPix localThreshold = getLocalThreshold(u, v);
        
        // 计算前方坐标（在逆透视变换后的图像上）
        SPos frontX = (SPos)x + dirFront[nxt][0];
        SPos frontY = (SPos)y + dirFront[nxt][1];
        // 计算左前方坐标（在逆透视变换后的图像上）
        SPos frontLeftX = (SPos)x + dirFrontLeft[nxt][0];
        SPos frontLeftY = (SPos)y + dirFrontLeft[nxt][1];
        
        // 获取像素值（使用逆透视变换后的图像）
        UPix pixelFront = 255;  // 默认白色
        UPix pixelFrontLeft = 255;  // 默认白色
        
        if(frontX >= 0 && frontX < MAXX && frontY >= 0 && frontY < MAXY) {
            pixelFront = getPixel((UPos)frontX, (UPos)frontY);
        }
        if(frontLeftX >= 0 && frontLeftX < MAXX && frontLeftY >= 0 && frontLeftY < MAXY) {
            pixelFrontLeft = getPixel((UPos)frontLeftX, (UPos)frontLeftY);
        }
        
        // 迷宫法巡线（按照用户提供的示例代码逻辑）
        if(pixelFront < localThreshold){  // 前面是黑的，原地右转
            nxt = (nxt + 1) % 4;
            turn++;
        } else if(pixelFrontLeft < localThreshold){  // 前面白，但左前方黑，扶墙直走
            // 在逆透视变换后的图像上按方向移动
            x = (UPos)frontX;
            y = (UPos)frontY;
            setNewPoint;
            turn = 0;
        } else {  // 前面白，左前方白，拐过去看看（跳到左前方并左转）
            x = (UPos)frontLeftX;
            y = (UPos)frontLeftY;
            nxt = (nxt + 3) % 4;  // 左转
            setNewPoint;
            turn = 0;
        }
    }
    #undef UDir
    #undef setNewPoint
}
void findBorderLineR(UPos x,UPos y){ // 寻右边
    // 直接在逆透视变换后的图像上进行边线检测，避免坐标转换误差
    // x, y 是逆透视变换后的坐标
    
    #define setNewPoint borderRPts[0][rptsN]=x;borderRPts[1][rptsN]=y;rptsN++
    #define UDir uint8
    UDir nxt=0;  // 初始方向：向上(0,-1)
    UDir turn=0; 
    rptsN=0;  
    setNewPoint;
    
    while(rptsN<MAXX+MAXY && turn<4 && regionIsValidIPT(x,y,2)){
        // 获得局部二值化阈值（在逆透视变换后的图像上）
        // 需要将IPT坐标转换为原始图像坐标来计算阈值
        UPos u = INV_PLOT[y][x][0];
        UPos v = INV_PLOT[y][x][1];
        UPix localThreshold = getLocalThreshold(u, v);
        
        // 计算前方坐标（在逆透视变换后的图像上）
        SPos frontX = (SPos)x + dirFront[nxt][0];
        SPos frontY = (SPos)y + dirFront[nxt][1];
        // 计算右前方坐标（右边线使用右前方）
        SPos frontRightX = (SPos)x + dirFrontRight[nxt][0];
        SPos frontRightY = (SPos)y + dirFrontRight[nxt][1];
        
        // 获取像素值（使用逆透视变换后的图像）
        UPix pixelFront = 255;  // 默认白色
        UPix pixelFrontRight = 255;  // 默认白色
        
        if(frontX >= 0 && frontX < MAXX && frontY >= 0 && frontY < MAXY) {
            pixelFront = getPixel((UPos)frontX, (UPos)frontY);
        }
        if(frontRightX >= 0 && frontRightX < MAXX && frontRightY >= 0 && frontRightY < MAXY) {
            pixelFrontRight = getPixel((UPos)frontRightX, (UPos)frontRightY);
        }
        
        // 迷宫法巡线（右边线对称处理：左边线右转，右边线左转）
        if(pixelFront < localThreshold){  // 前面是黑的，原地左转（与左边线相反）
            nxt = (nxt + 3) % 4;  // 左转
            turn++;
        } else if(pixelFrontRight < localThreshold){  // 前面白，但右前方黑，扶墙直走
            // 在逆透视变换后的图像上按方向移动
            x = (UPos)frontX;
            y = (UPos)frontY;
            setNewPoint;
            turn = 0;
        } else {  // 前面白，右前方白，拐过去看看（跳到右前方并右转）
            x = (UPos)frontRightX;
            y = (UPos)frontRightY;
            nxt = (nxt + 1) % 4;  // 右转（与左边线相反）
            setNewPoint;
            turn = 0;
        }
    }
    #undef UDir
    #undef setNewPoint
}
void triFiltering(UDPos ptsN,FPos *borderPts){   // 对巡线点三角滤波
    // borderPts是x坐标数组或y坐标数组，需要确定对应的数组
    // 确定是x坐标还是y坐标数组，以及对应的另一个数组
    FPos *otherPts;
    uint8 isXArray = FALSE;
    
    if(borderPts == borderLPts[0]){
        otherPts = borderLPts[1];
        isXArray = TRUE;
    } else if(borderPts == borderLPts[1]){
        otherPts = borderLPts[0];
        isXArray = FALSE;
    } else if(borderPts == borderRPts[0]){
        otherPts = borderRPts[1];
        isXArray = TRUE;
    } else if(borderPts == borderRPts[1]){
        otherPts = borderRPts[0];
        isXArray = FALSE;
    } else {
        // 无法确定，直接返回
        return;
    }
    
    if(ptsN <= 1) return;  // 点数太少，不需要滤波
    
    // 使用tmp1和tmp2存储滤波结果
    // 三角滤波：使用三角权重，距离中心越近权重越大
    for(UDPos i = 0; i < ptsN; i++){
        FPos sum = 0.0;
        FPos weightSum = 0.0;
        
        // 计算有效范围
        UDPos start = (i >= TRI_HALF_KERNEL) ? (i - TRI_HALF_KERNEL) : 0;
        UDPos end = (i + TRI_HALF_KERNEL < ptsN) ? (i + TRI_HALF_KERNEL) : (ptsN - 1);
        
        // 应用三角权重
        for(UDPos j = start; j <= end; j++){
            // 计算距离中心的距离
            UDPos dist = (j > i) ? (j - i) : (i - j);
            // 三角权重：距离越近权重越大，权重 = TRI_HALF_KERNEL + 1 - dist
            FPos weight = (FPos)(TRI_HALF_KERNEL + 1 - dist);
            if(weight < 0) weight = 0;
            
            sum += borderPts[j] * weight;
            weightSum += weight;
        }
        
        // 计算加权平均
        if(weightSum > 1e-6){
            tmp1[i] = sum / weightSum;
        } else {
            tmp1[i] = borderPts[i];
        }
    }
    
    // 将滤波结果复制回原数组
    for(UDPos i = 0; i < ptsN; i++){
        borderPts[i] = tmp1[i];
    }
}
void resamplePoints(FPos *borderPts,UDPos *num){ // 在折线上根据 RESAMPLE_DIS 等距重采样
    // borderPts是x坐标数组，对应的y坐标在borderPts+MAXX+MAXY位置
    // 通过指针偏移访问y坐标数组
    // 注意：borderLPts[2][MAXX+MAXY]的内存布局是连续的
    // borderLPts[0]是x数组，borderLPts[1]是y数组
    // 但作为一维数组传入时，我们需要知道y数组的位置
    
    if(*num <= 1) return;  // 点数太少，不需要重采样
    
    // 确定y坐标数组的位置
    // 通过比较指针地址判断是borderLPts还是borderRPts
    FPos *yPts;
    if(borderPts == borderLPts[0]){
        yPts = borderLPts[1];
    } else if(borderPts == borderRPts[0]){
        yPts = borderRPts[1];
    } else {
        // 无法确定，直接返回
        return;
    }
    
    FPos remain = 0.0;
    UDPos len = 0;
    UDPos maxNum = *num;  // 保存原始点数
    
    // 使用tmp1和tmp2存储重采样后的x和y坐标
    for(UDPos i = 0; i < maxNum - 1 && len < MAXX + MAXY; i++){
        FPos x0 = borderPts[i];
        FPos y0 = yPts[i];
        FPos x1 = borderPts[i + 1];
        FPos y1 = yPts[i + 1];
        
        FPos dx = x1 - x0;
        FPos dy = y1 - y0;
        FPos dn = sqrtf(dx * dx + dy * dy);
        
        if(dn < 1e-6) continue;  // 距离太近，跳过
        
        dx /= dn;  // 归一化方向向量
        dy /= dn;
        
        // 处理剩余距离
        while(remain < dn && len < MAXX + MAXY){
            tmp1[len] = x0 + dx * remain;  // x坐标
            tmp2[len] = y0 + dy * remain;  // y坐标
            len++;
            dn -= remain;
            remain = RESAMPLE_DIS;
        }
        remain -= dn;
    }
    
    // 将重采样后的点复制回原数组
    *num = len;
    for(UDPos i = 0; i < len; i++){
        borderPts[i] = tmp1[i];
        yPts[i] = tmp2[i];
    }
}
void getTurningAngles(FPos *borderPts,FAng *borderAng,UDPos num){ // 获得转角
    // borderPts是x坐标数组，需要访问对应的y坐标数组
    // 确定y坐标数组的位置
    FPos *yPts;
    if(borderPts == borderLPts[0]){
        yPts = borderLPts[1];
    } else if(borderPts == borderRPts[0]){
        yPts = borderRPts[1];
    } else {
        // 无法确定，初始化角度为0
        for(UDPos i = 0; i < num; i++){
            borderAng[i] = 0.0;
        }
        return;
    }
    
    // 计算局部角度变化率
    for(UDPos i = 0; i < num; i++){
        if(i == 0 || i >= num - 1){
            borderAng[i] = 0.0;
            continue;
        }
        
        // 获取前后参考点的索引
        UDPos idx1 = (i >= ANG_KERNAL) ? (i - ANG_KERNAL) : 0;
        UDPos idx2 = (i + ANG_KERNAL < num) ? (i + ANG_KERNAL) : (num - 1);
        
        // 计算前向向量（从idx1到i）
        FPos dx1 = borderPts[i] - borderPts[idx1];
        FPos dy1 = yPts[i] - yPts[idx1];
        FPos dn1 = sqrtf(dx1 * dx1 + dy1 * dy1);
        
        // 计算后向向量（从i到idx2）
        FPos dx2 = borderPts[idx2] - borderPts[i];
        FPos dy2 = yPts[idx2] - yPts[i];
        FPos dn2 = sqrtf(dx2 * dx2 + dy2 * dy2);
        
        if(dn1 < 1e-6 || dn2 < 1e-6){
            borderAng[i] = 0.0;
            continue;
        }
        
        // 归一化方向向量
        FPos c1 = dx1 / dn1;  // cos(前向角度)
        FPos s1 = dy1 / dn1;  // sin(前向角度)
        FPos c2 = dx2 / dn2;  // cos(后向角度)
        FPos s2 = dy2 / dn2;  // sin(后向角度)
        
        // 计算角度差：使用atan2计算两个向量的夹角
        // atan2(c1*s2 - c2*s1, c2*c1 + s2*s1) = atan2(sin(θ2-θ1), cos(θ2-θ1))
        borderAng[i] = atan2f(c1 * s2 - c2 * s1, c2 * c1 + s2 * s1);
    }
}
inline void findCorner(FAng *borderAng,UDPos num,uint8 dir){
    // 寻找角点
    uint8 LFound=FALSE,VFound=FALSE,isCurve=FALSE;
    
    if(num < 3) {
        // 点数太少，无法判断角点
        rstInflectPoint(VFound,LFound,isCurve,dir);
        return;
    }
    
    // 遍历所有点，判断角点类型
    // 使用角度变化率的绝对值来判断
    for(UDPos i = 1; i < num - 1; i++){
        FAng absAngle = (borderAng[i] > 0) ? borderAng[i] : -borderAng[i];  // 取绝对值
        
        // 锐角判断：角度变化率在 ANGV_THRES (0.3弧度 ≈ 17度) 以上，但小于直角阈值
        // 注意：用户提到的"80度以上"可能是度数，但代码中使用的是弧度
        // ANGV_THRES = 0.3弧度 ≈ 17度，如果用户说的是80度，需要约1.4弧度
        // 这里按照代码定义的阈值来判断
        if(absAngle > ANGV_THRES && absAngle < ANGL_MIN_THRES){
            VFound = TRUE;
            // 记录第一个锐角点的位置（VId在status.h中已声明为extern）
            if(dir == 0 && VId[0] == 0) VId[0] = i;
            if(dir == 1 && VId[1] == 0) VId[1] = i;
        }
        
        // 直角判断：角度变化率在 ANGL_MIN_THRES (0.5弧度 ≈ 29度) 到 ANGL_MAX_THRES (1.2弧度 ≈ 69度) 之间
        if(absAngle >= ANGL_MIN_THRES && absAngle <= ANGL_MAX_THRES){
            LFound = TRUE;
            // 记录第一个直角点的位置（LId在status.h中已声明为extern）
            if(dir == 0 && LId[0] == 0) LId[0] = i;
            if(dir == 1 && LId[1] == 0) LId[1] = i;
        }
        
        // 曲线判断：角度变化率在 CURVE_THRES (0.2弧度 ≈ 11度) 以上，但小于锐角阈值
        // 曲线通常是连续的小角度变化
        if(absAngle > CURVE_THRES && absAngle <= ANGV_THRES){
            // 检查连续几个点是否都有角度变化（曲线特征）
            uint8 curveCount = 0;
            for(UDPos j = (i > TP_HALF_KERNEL) ? (i - TP_HALF_KERNEL) : 0; 
                j < num && j <= i + TP_HALF_KERNEL; j++){
                FAng absAng = (borderAng[j] > 0) ? borderAng[j] : -borderAng[j];
                if(absAng > CURVE_THRES) curveCount++;
            }
            // 如果连续多个点都有角度变化，认为是曲线
            if(curveCount >= TP_HALF_KERNEL * 2){
                isCurve = TRUE;
            }
        }
    }
    
    // 如果采样点较少，降低阈值重新判断
    if(num < LOW_SAMPLE_ACTIVATE){
        // 使用更低的阈值重新判断
        for(UDPos i = 1; i < num - 1; i++){
            FAng absAngle = (borderAng[i] > 0) ? borderAng[i] : -borderAng[i];
            if(absAngle > ANGL_MIN_THRES_LOW_SAMPLE && !LFound){
                LFound = TRUE;
            }
        }
    }
    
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
    // 由于MAXX = MT9V03X_W，直接使用坐标（不需要转换）
    if(xl < LOSS_THRES) lostStatus|=1;
    if(xr > MAXX - 1 - LOSS_THRES) lostStatus|=2;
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
        // 由于MAXX = MT9V03X_W，直接使用坐标（不需要转换）
        if(((xl<LOSS_THRES&&xr>MAXX-1-LOSS_THRES) || ((xr-xl)>48 && (genAngle<2*PI/5 || genAngle>3*PI/5)) ) && curState==GoCross){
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
    // 优先方案：如果左右边线都检测到，计算中点作为中线（更准确）
    // 如果只有一边线，才使用平移方法
    if(lptsN > 5 && rptsN > 5 && (lostStatus & 3) == 0){
        // 左右边线都检测到，计算中点作为中线（更准确）
        // 使用较短的边线长度作为基准，避免越界
        UDPos minNum = (lptsN < rptsN) ? lptsN : rptsN;
        tptsN = minNum;
        
        // 使用左边线作为基准，为每个左边线点找到对应的右边线点
        for(UDPos i = 0; i < minNum && i < MAXX+MAXY; i++){
            // 在右边线上找Y坐标最接近的点（因为边线是沿Y方向延伸的）
            FPos targetY = borderLPts[1][i];
            UDPos bestRIdx = 0;
            FPos minDist = fabsf(borderRPts[1][0] - targetY);
            
            for(UDPos j = 1; j < rptsN; j++){
                FPos dist = fabsf(borderRPts[1][j] - targetY);
                if(dist < minDist){
                    minDist = dist;
                    bestRIdx = j;
                }
            }
            
            // 计算中点作为中线点
            trackPts[0][i] = (borderLPts[0][i] + borderRPts[0][bestRIdx]) / 2.0f;
            trackPts[1][i] = (borderLPts[1][i] + borderRPts[1][bestRIdx]) / 2.0f;
        }
    } else {
        // 只有一边线或边线点数不足，使用平移方法
        UDPos num=(trackState==TrackLeft?lptsN:rptsN);
        FPos *borderPtsX=trackState==TrackLeft?borderLPts[0]:borderRPts[0];
        FPos *borderPtsY=trackState==TrackLeft?borderLPts[1]:borderRPts[1];
        tptsN=num;
        
        // 偏移边线到中线：沿法向方向平移TRACK_DIS距离
        // 需要计算每个点的法向方向，然后沿法向平移
        for(UDPos i = 0; i < num && i < MAXX+MAXY; i++) {
            if(i == 0 || i >= num - 1){
                // 首尾点：使用切线方向近似
                UDPos nextIdx = (i == 0) ? 1 : (num - 2);
                FPos dx = borderPtsX[nextIdx] - borderPtsX[i];
                FPos dy = borderPtsY[nextIdx] - borderPtsY[i];
                FPos dn = sqrtf(dx * dx + dy * dy);
                
                if(dn > 1e-6){
                    // 归一化切线方向
                    dx /= dn;
                    dy /= dn;
                    // 法向方向（顺时针旋转90度）：(dx, dy) -> (-dy, dx)
                    // 左边线向右平移（法向方向），右边线向左平移（法向方向）
                    if(trackState == TrackLeft){
                        // 左边线：向右平移（法向为(-dy, dx)）
                        trackPts[0][i] = borderPtsX[i] - dy * TRACK_DIS;
                        trackPts[1][i] = borderPtsY[i] + dx * TRACK_DIS;
                    } else {
                        // 右边线：向左平移（法向为(dy, -dx)）
                        trackPts[0][i] = borderPtsX[i] + dy * TRACK_DIS;
                        trackPts[1][i] = borderPtsY[i] - dx * TRACK_DIS;
                    }
                } else {
                    // 距离太近，直接复制
                    trackPts[0][i] = borderPtsX[i];
                    trackPts[1][i] = borderPtsY[i];
                }
            } else {
                // 中间点：使用前后点的切线方向计算法向
                // 计算切线方向（从前一点到后一点）
                FPos dx = borderPtsX[i+1] - borderPtsX[i-1];
                FPos dy = borderPtsY[i+1] - borderPtsY[i-1];
                FPos dn = sqrtf(dx * dx + dy * dy);
                
                if(dn > 1e-6){
                    // 归一化切线方向
                    dx /= dn;
                    dy /= dn;
                    // 法向方向（顺时针旋转90度）：(dx, dy) -> (-dy, dx)
                    // 左边线向右平移，右边线向左平移
                    if(trackState == TrackLeft){
                        // 左边线：向右平移（法向为(-dy, dx)）
                        trackPts[0][i] = borderPtsX[i] - dy * TRACK_DIS;
                        trackPts[1][i] = borderPtsY[i] + dx * TRACK_DIS;
                    } else {
                        // 右边线：向左平移（法向为(dy, -dx)）
                        trackPts[0][i] = borderPtsX[i] + dy * TRACK_DIS;
                        trackPts[1][i] = borderPtsY[i] - dx * TRACK_DIS;
                    }
                } else {
                    // 距离太近，直接复制
                    trackPts[0][i] = borderPtsX[i];
                    trackPts[1][i] = borderPtsY[i];
                }
            }
        }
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
    // 由于MAXX = MT9V03X_W，borderLPts中存储的就是原始图像坐标
    if(borderLPts[0][lptsN-1] < 3) return TRUE;
    if(borderLPts[0][lptsN-1]<=1.0*MAXX/4) return TRUE;
    return FALSE;
}
uint8 rGoesOut(){   // 同理
    if((lostStatus&2)!=0) return TRUE;
    // 由于MAXX = MT9V03X_W，borderRPts中存储的就是原始图像坐标
    if(borderRPts[0][rptsN-1] > MAXX - 1 - 3) return TRUE;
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

// 在二值化图像上标记边线点（用于检验边线检测结果）
// 使用反转颜色方式：在黑色区域用白色标记，在白色区域用黑色标记，确保可见
void markBorderLinesOnBinary(void){
    // 在二值化图像上标记左边线点
    for(UDPos i = 0; i < lptsN; i++){
        UPos x = (UPos)clip(borderLPts[0][i], 0, MT9V03X_W - 1);
        UPos y = (UPos)clip(borderLPts[1][i], 0, MT9V03X_H - 1);
        
        // 检查当前像素是黑还是白，然后反转颜色标记
        UPix currentPixel = binaryImg[y][x];
        UPix markColor = (currentPixel < 128) ? 255 : 0;  // 黑色区域用白色标记，白色区域用黑色标记
        
        // 绘制较大的十字标记（3x3区域），确保可见
        // 中心点
        binaryImg[y][x] = markColor;
        
        // 上下左右各2个像素
        for(int offset = 1; offset <= 2; offset++){
            if(y >= offset) binaryImg[y-offset][x] = markColor;
            if(y < MT9V03X_H - offset) binaryImg[y+offset][x] = markColor;
            if(x >= offset) binaryImg[y][x-offset] = markColor;
            if(x < MT9V03X_W - offset) binaryImg[y][x+offset] = markColor;
        }
        
        // 可选：画一个方框边框，更明显
        // 左上角
        if(y > 0 && x > 0) binaryImg[y-1][x-1] = markColor;
        // 右上角
        if(y > 0 && x < MT9V03X_W - 1) binaryImg[y-1][x+1] = markColor;
        // 左下角
        if(y < MT9V03X_H - 1 && x > 0) binaryImg[y+1][x-1] = markColor;
        // 右下角
        if(y < MT9V03X_H - 1 && x < MT9V03X_W - 1) binaryImg[y+1][x+1] = markColor;
    }
    
    // 在二值化图像上标记右边线点（使用相同的反转颜色方式）
    for(UDPos i = 0; i < rptsN; i++){
        UPos x = (UPos)clip(borderRPts[0][i], 0, MT9V03X_W - 1);
        UPos y = (UPos)clip(borderRPts[1][i], 0, MT9V03X_H - 1);
        
        // 检查当前像素是黑还是白，然后反转颜色标记
        UPix currentPixel = binaryImg[y][x];
        UPix markColor = (currentPixel < 128) ? 255 : 0;  // 黑色区域用白色标记，白色区域用黑色标记
        
        // 绘制较大的十字标记（3x3区域），确保可见
        // 中心点
        binaryImg[y][x] = markColor;
        
        // 上下左右各2个像素
        for(int offset = 1; offset <= 2; offset++){
            if(y >= offset) binaryImg[y-offset][x] = markColor;
            if(y < MT9V03X_H - offset) binaryImg[y+offset][x] = markColor;
            if(x >= offset) binaryImg[y][x-offset] = markColor;
            if(x < MT9V03X_W - offset) binaryImg[y][x+offset] = markColor;
        }
        
        // 可选：画一个方框边框，更明显
        // 左上角
        if(y > 0 && x > 0) binaryImg[y-1][x-1] = markColor;
        // 右上角
        if(y > 0 && x < MT9V03X_W - 1) binaryImg[y-1][x+1] = markColor;
        // 左下角
        if(y < MT9V03X_H - 1 && x > 0) binaryImg[y+1][x-1] = markColor;
        // 右下角
        if(y < MT9V03X_H - 1 && x < MT9V03X_W - 1) binaryImg[y+1][x+1] = markColor;
    }
}

// 打印边线检测结果（用于串口调试）
void printBorderLineInfo(void){
    static uint32 frameCount = 0;
    frameCount++;
    
    // 每10帧打印一次，避免输出过多
    if(frameCount % 10 == 0){
        printf("=== 边线检测结果 ===\r\n");
        printf("左边线点数: %d\r\n", lptsN);
        printf("右边线点数: %d\r\n", rptsN);
        printf("阈值: %d\r\n", THRES);
        printf("丢失状态: %d (1=左丢, 2=右丢, 3=全丢)\r\n", lostStatus);
        
        // 打印前5个左边线点坐标
        if(lptsN > 0){
            printf("左边线前5个点: ");
            UDPos printCount = (lptsN < 5) ? lptsN : 5;
            for(UDPos i = 0; i < printCount; i++){
                printf("(%.1f,%.1f) ", borderLPts[0][i], borderLPts[1][i]);
            }
            printf("\r\n");
        }
        
        // 打印前5个右边线点坐标
        if(rptsN > 0){
            printf("右边线前5个点: ");
            UDPos printCount = (rptsN < 5) ? rptsN : 5;
            for(UDPos i = 0; i < printCount; i++){
                printf("(%.1f,%.1f) ", borderRPts[0][i], borderRPts[1][i]);
            }
            printf("\r\n");
        }
        
        // 判断边线检测是否成功
        if(lptsN > 0 && rptsN > 0){
            printf("边线检测: 成功 (左右边线都已检测到)\r\n");
        } else if(lptsN > 0){
            printf("边线检测: 部分成功 (仅左边线)\r\n");
        } else if(rptsN > 0){
            printf("边线检测: 部分成功 (仅右边线)\r\n");
        } else {
            printf("边线检测: 失败 (未检测到边线)\r\n");
        }
        printf("==================\r\n");
    }
}

// 生成逆透视变换后的二值化图像到outImg缓冲区（用于调试显示）
// 将原始二值化图像进行逆透视变换
void genBinaryImageIPT(void){
    // 对逆透视变换后的每个像素，从原始二值化图像中采样
    for(UPos y = 0; y < MAXY; y++) {
        for(UPos x = 0; x < MAXX; x++) {
            // 使用逆透视变换表，获取原始图像中的坐标
            UPos u = INV_PLOT[y][x][0];
            UPos v = INV_PLOT[y][x][1];
            
            // 边界检查
            if(u >= MT9V03X_W) u = MT9V03X_W - 1;
            if(v >= MT9V03X_H) v = MT9V03X_H - 1;
            
            // 从原始二值化图像中获取像素值
            outImg[y][x] = binaryImg[v][u];
        }
    }
}

// 辅助函数：查找原始坐标(u,v)对应的逆透视变换后坐标
static void findIPTCoord(UPos u, UPos v, UPos *outX, UPos *outY){
    FPos minDist = 1e10;
    FPos bestX = 0, bestY = 0;
    
    // 估算搜索范围：逆透视变换通常是连续的，所以从中心开始搜索
    UPos centerY = v * MAXY / MT9V03X_H;
    UPos centerX = u * MAXX / MT9V03X_W;
    
    // 扩大搜索范围，确保能找到映射（逆透视变换可能非线性较强）
    int searchRange = 20;  // 从10增加到20，提高搜索成功率
    UPos startY = (centerY > searchRange) ? (centerY - searchRange) : 0;
    UPos endY = (centerY + searchRange < MAXY) ? (centerY + searchRange) : MAXY - 1;
    UPos startX = (centerX > searchRange) ? (centerX - searchRange) : 0;
    UPos endX = (centerX + searchRange < MAXX) ? (centerX + searchRange) : MAXX - 1;
    
    // 如果估算位置超出范围，扩大搜索
    if(startY >= MAXY || endY < 0 || startX >= MAXX || endX < 0){
        startY = 0;
        endY = MAXY - 1;
        startX = 0;
        endX = MAXX - 1;
    }
    
    for(UPos y = startY; y <= endY && y < MAXY; y++){
        for(UPos x = startX; x <= endX && x < MAXX; x++){
            UPos mappedU = INV_PLOT[y][x][0];
            UPos mappedV = INV_PLOT[y][x][1];
            
            // 计算距离（使用平方距离，避免开方运算）
            FPos dist = (mappedU - u) * (mappedU - u) + (mappedV - v) * (mappedV - v);
            
            if(dist < minDist){
                minDist = dist;
                bestX = x;
                bestY = y;
            }
        }
    }
    
    *outX = (UPos)bestX;
    *outY = (UPos)bestY;
}

// 辅助函数：在逆透视变换后的图像上标记点（边线用）
static void markPointIPT(UPos x, UPos y){
    x = (UPos)clip(x, 0, MAXX - 1);
    y = (UPos)clip(y, 0, MAXY - 1);
    
    // 反转颜色标记
    UPix currentPixel = outImg[y][x];
    UPix markColor = (currentPixel < 128) ? 255 : 0;
    
    // 绘制较大的十字标记，确保可见（边线用十字）
    outImg[y][x] = markColor;
    for(int offset = 1; offset <= 2; offset++){
        if(y >= offset) outImg[y-offset][x] = markColor;
        if(y < MAXY - offset) outImg[y+offset][x] = markColor;
        if(x >= offset) outImg[y][x-offset] = markColor;
        if(x < MAXX - offset) outImg[y][x+offset] = markColor;
    }
    
    // 添加四个角的标记，形成方框
    if(y > 0 && x > 0) outImg[y-1][x-1] = markColor;
    if(y > 0 && x < MAXX - 1) outImg[y-1][x+1] = markColor;
    if(y < MAXY - 1 && x > 0) outImg[y+1][x-1] = markColor;
    if(y < MAXY - 1 && x < MAXX - 1) outImg[y+1][x+1] = markColor;
}

// 辅助函数：在逆透视变换后的图像上标记中线点（使用不同样式）
static void markTrackPointIPT(UPos x, UPos y){
    x = (UPos)clip(x, 0, MAXX - 1);
    y = (UPos)clip(y, 0, MAXY - 1);
    
    // 反转颜色标记
    UPix currentPixel = outImg[y][x];
    UPix markColor = (currentPixel < 128) ? 255 : 0;
    
    // 中线用圆点标记（3x3实心圆），与边线的十字区分
    // 绘制3x3的实心方块
    for(int dy = -1; dy <= 1; dy++){
        for(int dx = -1; dx <= 1; dx++){
            int nx = (int)x + dx;
            int ny = (int)y + dy;
            if(nx >= 0 && nx < MAXX && ny >= 0 && ny < MAXY){
                outImg[ny][nx] = markColor;
            }
        }
    }
}

// 将边线点标记到逆透视变换后的图像上（边线点已经在IPT坐标系中）
void convertBorderPointsToIPT(void){
    // 边线点现在直接在逆透视变换后的坐标系中，直接标记即可
    // 在逆透视变换后的图像上标记左边线点
    for(UDPos i = 0; i < lptsN; i++){
        UPos x = (UPos)clip(borderLPts[0][i], 0, MAXX - 1);
        UPos y = (UPos)clip(borderLPts[1][i], 0, MAXY - 1);
        markPointIPT(x, y);  // 边线用十字标记
    }
    
    // 在逆透视变换后的图像上标记右边线点
    for(UDPos i = 0; i < rptsN; i++){
        UPos x = (UPos)clip(borderRPts[0][i], 0, MAXX - 1);
        UPos y = (UPos)clip(borderRPts[1][i], 0, MAXY - 1);
        markPointIPT(x, y);  // 边线用十字标记
    }
}

// 将中线点转换到逆透视变换后的坐标并标记（用于验证中线）
void convertTrackPointsToIPT(void){
    // 中线点已经在逆透视变换后的坐标系统中（trackPts存储的就是IPT坐标）
    // 直接在outImg上标记中线点
    for(UDPos i = 0; i < tptsN; i++){
        UPos x = (UPos)clip(trackPts[0][i], 0, MAXX - 1);
        UPos y = (UPos)clip(trackPts[1][i], 0, MAXY - 1);
        
        // 中线用圆点标记（3x3实心方块），与边线的十字区分
        markTrackPointIPT(x, y);
    }
}
