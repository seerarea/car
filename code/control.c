/*
 * controler.c
 *
 *  Created on: 2024年12月1日
 *      Author: peril
 */

#include "control.h"
FPos aimDis=40;  // 预瞄点距离（像素单位），需根据赛道宽度≥45cm和实际标定调整
void getTrackState(){
    if(lostStatus==0){
        if(lptsN>rptsN) trackState=TrackLeft;
        else if(lptsN<rptsN) trackState=TrackRight;
    }
}
float CIRCLE_AIM=43;
void updCtrlVal(){

    // 根据速度与状态，调整预瞄点距离
    aimDis = 40; // 占位代码，待实现

    if(tptsN<2){tptsN=5;}
    // 以下变量保留用于将来实现二分查找等算法
    // int l=0,r=tptsN-1,mid;
    double x,y;         // 预瞄点坐标
    // 获取预瞄点坐标
    // 占位代码，待实现
    x = trackPts[0][tptsN/2];
    y = trackPts[1][tptsN/2];
    // 计算舵机打角与两轮差速
    curDir=atan((FRONTWHEEL_X-x)/(FRONTWHEEL_Y-y));
    if(FRONTWHEEL_X-x>1e-10){
        double radius=((FRONTWHEEL_X-x)*(FRONTWHEEL_X-x)+(FRONTWHEEL_Y-y)*(FRONTWHEEL_Y-y))/2/(FRONTWHEEL_X-x);  // 转弯半径，以左转为正
        setTargetSpeedL(targetV*sqrt((radius-CAR_HALF_WIDTH)*(radius-CAR_HALF_WIDTH)+(CAR_HALF_LENGTH)*(CAR_HALF_LENGTH))/fabs(radius));
        setTargetSpeedR(targetV*sqrt((radius+CAR_HALF_WIDTH)*(radius+CAR_HALF_WIDTH)+(CAR_HALF_LENGTH)*(CAR_HALF_LENGTH))/fabs(radius));
    }else{
        setTargetSpeedL(targetV);
        setTargetSpeedR(targetV);
    }
}

inline uint8 lCircleFound(){
    // 左圆环检测（根据图片特征）：
    // 1. 左下角存在角点（V型角点，且位置较近）
    // 2. 右边连续，左边线出去早（右边丢线少，左边丢线多）
    // 3. 搜索截止行很远（右边线点数多）
    // 4. 双边丢线少（未丢线）
    // 5. 边线点数足够（避免边线不稳定时的误判）
    // 6. V型角点位置更严格（<30而不是<37），避免弯道误判
    // 7. 点数差异更大（rptsN > lptsN + 5），确保是明显的圆环特征
    return (lptVFound()&&VId[0]<30) &&           // 左边线检测到V型角点，且角点位置更近（<30）
           (lostStatus&1)==0 && (lostStatus&2)==0 &&  // 未丢线（双边丢线少）
           (!rptVFound()) && (!rptLFound()) &&  // 右边线没有V型或L型角点
           rptsN > lptsN + 5 &&                 // 右边线点数明显多（点数差异>5，避免弯道误判）
           lptsN > 10 && rptsN > 10;            // 边线点数足够（避免不稳定时的误判）
}
inline uint8 rCircleFound(){
    // 右圆环检测（对称）：
    // 1. 右下角存在角点（V型角点，且位置较近）
    // 2. 左边连续，右边线出去早（左边丢线少，右边丢线多）
    // 3. 搜索截止行很远（左边线点数多）
    // 4. 双边丢线少（未丢线）
    // 5. 边线点数足够（避免边线不稳定时的误判）
    // 6. V型角点位置更严格（<30而不是<37），避免弯道误判
    // 7. 点数差异更大（lptsN > rptsN + 5），确保是明显的圆环特征
    return (rptVFound()&&VId[1]<30) &&           // 右边线检测到V型角点，且角点位置更近（<30）
           (lostStatus&1)==0 && (lostStatus&2)==0 &&  // 未丢线（双边丢线少）
           (!lptVFound()) && (!lptLFound()) &&  // 左边线没有V型或L型角点
           lptsN > rptsN + 5 &&                 // 左边线点数明显多（点数差异>5，避免弯道误判）
           lptsN > 10 && rptsN > 10;            // 边线点数足够（避免不稳定时的误判）
}
inline uint8 crossFound(){
    // 添加边线点数检查，避免边线不稳定时的误判
    if(lptsN < 10 || rptsN < 10){
        return FALSE;  // 边线点数不足，不可能是十字路口
    }
    
    if((rptLFound()&&lptLFound())){
        return 1;
    }else if(rptLFound()&&((lGoesOut()&&rGoesOut()))){
        return 2;
    }else if(lptLFound()&&((rGoesOut()&&lGoesOut()))){
        return 3;
    }
    return FALSE;
}
inline uint8 rampDetect(){
    return lostStatus==0 && lptsN>10 && rptsN>10 && (!lptJFound()) && (!lptLFound()) && (!lptVFound()) && (!rptJFound())
            && (!rptLFound()) &&(!rptVFound()) && (borderRPts[0][lptsN-2]-borderLPts[0][lptsN-2])>RAMP_THRES;
}
inline uint8 rampDetectDown(){
    return lostStatus==0 && (!lptJFound()) && (!lptLFound()) && (!lptVFound()) && (!rptJFound())
            && (!rptLFound()) &&(!rptVFound()) && (borderRPts[0][lptsN-2]-borderLPts[0][lptsN-2])>RAMP_THRES_DOWN;
}

// 这些东西应该放到头文件里去……，不过为了调试逻辑方便放在这里也未尝不可，用到啥就用啥
uint16 cirReady=0;
uint8 rampFlag=0;
float CURVE_DEFAULT=5.0;
float STRAIGHT_DEFAULT=9.0;
float CIR_RUN_DEFAULT=6.0;
#define CROSS_SPEED (6.0)
#define CROSS_MID_SPEED (5.0)
#define UP_RAMP_SPEED (7.0)
#define RAMP_SPEED (6.0)
#define DOWN_RAMP_SPEED (4.0)
#define CIR_SPEED (5.0)
#define CURVE_LATER (0.5)  // 增加弯道退出延迟，避免弯道未走完就退出
#define STRAIGHT_LATER (0.1)
#define CIRCLE_LATER (0.1)

void updState(){
    getTrackState();
    // 这部分代码是灵魂！如何切换状态，请想清楚！！
    
    // 静态变量用于延迟退出（避免频繁状态切换）
    static uint32 curveExitDelay = 0;
    static uint32 crossExitDelay = 0;
    // 已移除 rampExitDelay，因为赛道中没有上下坡
    
    // 记录上一个状态，用于检测状态变化
    static CurState lastState = GoStraight;
    static uint32 statePrintCounter = 0;
    
    // ========== 稳定性检查：连续多帧检测到才切换状态 ==========
    // 避免因边线检测不稳定导致的误判
    static uint32 circleConfirmCount = 0;      // 圆环确认计数器
    static uint32 crossConfirmCount = 0;       // 十字路口确认计数器
    static uint32 curveConfirmCount = 0;       // 曲线确认计数器
    
    // ========== 圆环子状态切换稳定性检查计数器 ==========
    static uint32 circlePreConfirmCount = 0;      // CircleFound → CirclePre 确认计数器
    static uint32 circleInConfirmCount = 0;       // CirclePre → CircleIn 确认计数器
    static uint32 circleRunPreConfirmCount = 0;   // CircleIn → CircleRunPre 确认计数器
    static uint32 circleRunConfirmCount = 0;       // CircleRunPre → CircleRun 确认计数器
    static uint32 circleOutFoundConfirmCount = 0;  // CircleRun → CircleOutFound 确认计数器
    static uint32 circleOutPreConfirmCount = 0;    // CircleOutFound → CircleOutPre 确认计数器
    static uint32 circleOutConfirmCount = 0;       // CircleOutPre → CircleOut 确认计数器
    static uint32 circleEndConfirmCount = 0;       // CircleOut → CircleEnd 确认计数器
    static uint32 circleExitConfirmCount = 0;      // CircleEnd → GoStraight 确认计数器
    
    #define CONFIRM_FRAMES (5)  // 需要连续5帧检测到才切换状态
    #define CIRCLE_SUBSTATE_CONFIRM_FRAMES (3)  // 圆环子状态需要连续3帧确认（比主状态切换更敏感）
    
    // 状态切换逻辑（在switch之前判断，避免状态卡死）
    // 注意：某些状态切换在camera.c中完成（如GoCross → GoCrossMid）
    
    // 状态名称数组（统一使用，定义在函数开始处）
    const char* stateNames[] = {
        "Stop", "Straight", "Curve", "Cross", "CrossMid",
        "UpRamp", "Ramp", "DownRamp", "Circle", "CrossAfter"
    };
    
    // ========== 暂时禁用停车逻辑，强制从StopCar状态切换回GoStraight ==========
    // 如果当前是StopCar状态，强制切换回GoStraight，用于调试其他路况检测
    if(curState == StopCar){
        curState = GoStraight;
        printf("[切换] Stop -> Straight (停车逻辑已禁用，用于调试)\r\n");
    }
    
    // 1. 圆环检测（优先级最高，因为圆环是特殊场景）
    // 添加稳定性检查：需要连续多帧检测到才切换
    // 特别注意：如果当前在GoCurve状态，需要更严格的条件（更多帧确认）避免误判
    if(curState != GoCircle && curState != StopCar){
        if(lCircleFound() || rCircleFound()){
            circleConfirmCount++;
            // 如果当前在弯道状态，需要更多帧确认（10帧而不是5帧）
            uint32 requiredFrames = (curState == GoCurve) ? (CONFIRM_FRAMES * 2) : CONFIRM_FRAMES;
            if(circleConfirmCount >= requiredFrames){
                // 连续足够帧都检测到，确认切换
                if(lCircleFound()){
                    curState = GoCircle;
                    circleDir = LeftCircle;
                    circleState = CircleFound;
                    cirReady = 0;
                } else if(rCircleFound()){
                    curState = GoCircle;
                    circleDir = RightCircle;
                    circleState = CircleFound;
                    cirReady = 0;
                }
                circleConfirmCount = 0;  // 重置计数器
            }
        } else {
            // 未检测到，重置计数器
            circleConfirmCount = 0;
        }
    } else {
        // 已经在圆环状态，重置计数器
        circleConfirmCount = 0;
    }
    
    // 2. 十字路口检测（优先级较高）
    // 添加稳定性检查：需要连续多帧检测到才切换
    if(curState != GoCross && curState != GoCrossMid && curState != GoCrossAfter && curState != GoCircle && curState != StopCar){
        uint8 crossType = crossFound();
        if(crossType != FALSE){
            crossConfirmCount++;
            if(crossConfirmCount >= CONFIRM_FRAMES){
                // 连续5帧都检测到，确认切换
                curState = GoCross;
                crossConfirmCount = 0;  // 重置计数器
            }
        } else {
            // 未检测到，重置计数器
            crossConfirmCount = 0;
        }
    } else {
        // 已经在十字路口状态，重置计数器
        crossConfirmCount = 0;
    }
    
    // 3. 曲线检测（优先级较低，因为曲线是常见场景）
    // 注意：已移除坡道检测，因为赛道中没有上下坡
    // 添加稳定性检查：需要连续多帧检测到才切换
    if(curState != GoCurve && curState != GoCross && curState != GoCrossMid && curState != GoCrossAfter && 
       curState != GoCircle && curState != StopCar){
        // 检测到J型角点（曲线特征）
        // 添加边线点数检查，避免边线不稳定时的误判
        if((lptJFound() || rptJFound()) && lptsN > 10 && rptsN > 10 && (lostStatus & 3) == 0){
            curveConfirmCount++;
            if(curveConfirmCount >= CONFIRM_FRAMES){
                // 连续5帧都检测到，确认切换
                curState = GoCurve;
                curveExitDelay = 0;  // 重置延迟
                curveConfirmCount = 0;  // 重置计数器
            }
        } else {
            // 未检测到或条件不满足，重置计数器
            curveConfirmCount = 0;
        }
    } else {
        // 已经在曲线状态，重置计数器
        curveConfirmCount = 0;
    }
    
    // 检测状态变化并输出（统一格式）
    if(curState != lastState){
        printf("[切换] %s -> %s", stateNames[lastState], stateNames[curState]);
        // 如果是圆环，显示方向
        if(curState == GoCircle){
            if(circleDir == LeftCircle) printf("(左)");
            else if(circleDir == RightCircle) printf("(右)");
        }
        // 如果是十字路口，显示类型
        else if(curState == GoCross){
            uint8 crossType = crossFound();
            if(crossType != FALSE) printf("(T%d)", crossType);
        }
        printf("\r\n");
        lastState = curState;
    }
    
    // 定期输出当前状态和检测信息（每50帧输出一次，简化格式）
    statePrintCounter++;
    if(statePrintCounter >= 50){
        statePrintCounter = 0;
        
        // 简化输出：状态 | 速度 | 特征
        printf("[状态] %s | V:%.1f | ", stateNames[curState], targetV);
        
        // 特征简写：V=锐角, L=直角, J=曲线, C=圆环, X=十字, LOST=丢线
        if(lptVFound() || rptVFound()) printf("V ");
        if(lptLFound() || rptLFound()) printf("L ");
        if(lptJFound() || rptJFound()) printf("J ");
        if(lCircleFound() || rCircleFound()) printf("C ");
        if(crossFound()) printf("X ");
        if(lostStatus != 0) printf("LOST:%d ", lostStatus);
        printf("\r\n");
    }
    
    // 状态执行和退出条件
    switch(curState){
        case StopCar: // stopCar 由camera.c中设置（暂时禁用）
            // 停车逻辑已禁用，这里不应该被执行到
            // 如果执行到这里，强制切换回GoStraight
            curState = GoStraight;
            targetV = STRAIGHT_DEFAULT;
            printf("[警告] StopCar状态被执行，已强制切换回GoStraight\r\n");
            break;
            
        case GoStraight:
            targetV=STRAIGHT_DEFAULT; // 直线加速
            // 保持在直线状态，直到检测到其他特征
            break;
            
        case GoCurve:
            targetV=CURVE_DEFAULT; // 曲线减速
            // 曲线特征消失，回到直线
            // 改进：使用更稳定的退出条件，避免因边线检测不稳定导致过早退出
            // 需要连续多帧都没有J型角点且未丢线，才认为弯道结束
            if(!lptJFound() && !rptJFound() && lostStatus == 0 && lptsN > 10 && rptsN > 10){
                // 使用延迟退出，避免频繁切换
                curveExitDelay++;
                if(curveExitDelay > (uint32)(CURVE_LATER * 100)){  // 延迟CURVE_LATER秒（0.5秒=50帧）
                    curState = GoStraight;
                    curveExitDelay = 0;
                    // 状态切换输出在函数开始处统一处理
                }
            } else {
                // 如果检测到J型角点，或者丢线，或者边线点数不足，说明还在弯道中
                // 使用递减而不是直接重置，避免因单帧抖动导致过早退出
                // 但递减速度要快，确保真的走出弯道时能及时退出
                if(curveExitDelay > 10){
                    curveExitDelay -= 2;  // 快速递减，但保留一些计数
                } else {
                    curveExitDelay = 0;  // 计数器较小时直接重置
                }
            }
            break;
            
        case GoCross:   // 这里到GoCrossMid的状态切换在camera.c中完成
            targetV=CROSS_SPEED;
            // 状态切换在camera.c的imageProcess()中完成
            break;
            
        case GoCrossMid:
            targetV=CROSS_MID_SPEED;
            // 状态切换在camera.c的imageProcess()中完成
            break;
            
        case GoCrossAfter:
            targetV=CROSS_MID_SPEED;
            // 十字路口通过后，回到直线
            // 改进：使用更严格的条件，需要连续多帧确认才退出
            if(lostStatus == 0 && lptsN > 10 && rptsN > 10 && 
               !lptLFound() && !rptLFound() && !crossFound()){
                // 未丢线、边线点数足够、没有十字路口特征，开始计数
                crossExitDelay++;
                if(crossExitDelay > (uint32)(STRAIGHT_LATER * 100)){
                    curState = GoStraight;
                    crossExitDelay = 0;
                    // 状态切换输出在函数开始处统一处理
                }
            } else {
                // 如果检测到十字路口特征，或者丢线，或者边线点数不足，重置延迟
                if(crossExitDelay > 10){
                    crossExitDelay -= 2;  // 递减而不是直接重置
                } else {
                    crossExitDelay = 0;
                }
            }
            break;
            
        // 已移除坡道相关状态（GoUpRamp, GoRamp, GoDownRamp），因为赛道中没有上下坡
        // case GoUpRamp:
        // case GoRamp:
        // case GoDownRamp:
            
        case GoCircle:
            targetV=CIR_SPEED; // 圆环中速
            // ========== 圆环子状态切换稳定性检查 ==========
            // 使用静态变量记录子状态切换的确认计数，避免单帧误判
            // 注意：static变量必须在函数开始处定义，不能在case内部定义
            // 这些变量在函数开始处已定义（见函数开始部分）
            #define CIRCLE_SUBSTATE_CONFIRM_FRAMES (3)  // 圆环子状态需要连续3帧确认（比主状态切换更敏感）
            
            switch(circleState){
                case CircleFound:
                    // 进环预备：角点消失，角点侧丢线或边界起始点变高
                    // 左圆环：左下角角点消失，左边界起始点变高或丢线
                    // 右圆环：右下角角点消失，右边界起始点变高或丢线
                    if(circleDir == LeftCircle){
                        // 左下角角点消失，且（左丢线 或 左边界起始点变高）
                        if(!lptVFound() && ((lostStatus & 1) || lGoesOut())){
                            circlePreConfirmCount++;
                            if(circlePreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                                circleState = CirclePre;
                                circlePreConfirmCount = 0;
                            }
                        } else {
                            circlePreConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle){
                        // 右下角角点消失，且（右丢线 或 右边界起始点变高）
                        if(!rptVFound() && ((lostStatus & 2) || rGoesOut())){
                            circlePreConfirmCount++;
                            if(circlePreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                                circleState = CirclePre;
                                circlePreConfirmCount = 0;
                            }
                        } else {
                            circlePreConfirmCount = 0;
                        }
                    }
                    break;
                    
                case CirclePre:
                    // 角点消失，角点侧丢线，等待进入圆环
                    if(circleDir == LeftCircle && !(lostStatus & 1) && lptsN > 5){
                        circleInConfirmCount++;
                        if(circleInConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleIn;
                            circleInConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && !(lostStatus & 2) && rptsN > 5){
                        circleInConfirmCount++;
                        if(circleInConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleIn;
                            circleInConfirmCount = 0;
                        }
                    } else {
                        circleInConfirmCount = 0;
                    }
                    break;
                    
                case CircleIn:
                    // 进环：右边连续，左边呈弧段，线出屏幕早（左圆环）
                    // 或：左边连续，右边呈弧段，线出屏幕早（右圆环）
                    // 等待非角点侧丢线
                    if(circleDir == LeftCircle && (lostStatus & 2)){
                        // 左圆环：右边丢线（非角点侧丢线）
                        circleRunPreConfirmCount++;
                        if(circleRunPreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleRunPre;
                            circleRunPreConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && (lostStatus & 1)){
                        // 右圆环：左边丢线（非角点侧丢线）
                        circleRunPreConfirmCount++;
                        if(circleRunPreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleRunPre;
                            circleRunPreConfirmCount = 0;
                        }
                    } else {
                        circleRunPreConfirmCount = 0;
                    }
                    break;
                    
                case CircleRunPre:
                    // 角点侧不丢线，非角点侧丢线，进入圆环运行
                    if(circleDir == LeftCircle && !(lostStatus & 2) && rptsN > 5){
                        circleRunConfirmCount++;
                        if(circleRunConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleRun;
                            circleRunConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && !(lostStatus & 1) && lptsN > 5){
                        circleRunConfirmCount++;
                        if(circleRunConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleRun;
                            circleRunConfirmCount = 0;
                        }
                    } else {
                        circleRunConfirmCount = 0;
                    }
                    break;
                    
                case CircleRun:
                    // 环内：同正常弯道，右无角点（左圆环）或左无角点（右圆环）
                    // 出环：发现新角点（出口）
                    // 左圆环：右侧角点（右侧线从右侧出图像）
                    // 右圆环：左侧角点（左侧线从左侧出图像）
                    if(circleDir == LeftCircle && (rptVFound() || rptLFound())){
                        // 左圆环：右侧角点（V型或L型）
                        circleOutFoundConfirmCount++;
                        if(circleOutFoundConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleOutFound;
                            circleOutFoundConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && (lptVFound() || lptLFound())){
                        // 右圆环：左侧角点（V型或L型）
                        circleOutFoundConfirmCount++;
                        if(circleOutFoundConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleOutFound;
                            circleOutFoundConfirmCount = 0;
                        }
                    } else {
                        circleOutFoundConfirmCount = 0;
                    }
                    break;
                    
                case CircleOutFound:
                    // 发现新角点（出口），等待角点侧丢线
                    // 左圆环：右侧角点，等待右侧丢线
                    // 右圆环：左侧角点，等待左侧丢线
                    if(circleDir == LeftCircle && (lostStatus & 2)){
                        circleOutPreConfirmCount++;
                        if(circleOutPreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleOutPre;
                            circleOutPreConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && (lostStatus & 1)){
                        circleOutPreConfirmCount++;
                        if(circleOutPreConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleOutPre;
                            circleOutPreConfirmCount = 0;
                        }
                    } else {
                        circleOutPreConfirmCount = 0;
                    }
                    break;
                    
                case CircleOutPre:
                    // 角点侧丢线，等待角点侧不丢线
                    // 左圆环：右侧角点消失，边界起始点变高，右线连续
                    // 右圆环：左侧角点消失，边界起始点变高，左线连续
                    if(circleDir == LeftCircle){
                        // 左圆环：右侧角点消失，右线连续（未丢线）
                        if(!rptVFound() && !rptLFound() && !(lostStatus & 2) && rptsN > 5){
                            circleOutConfirmCount++;
                            if(circleOutConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                                circleState = CircleOut;
                                circleOutConfirmCount = 0;
                            }
                        } else {
                            circleOutConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle){
                        // 右圆环：左侧角点消失，左线连续（未丢线）
                        if(!lptVFound() && !lptLFound() && !(lostStatus & 1) && lptsN > 5){
                            circleOutConfirmCount++;
                            if(circleOutConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                                circleState = CircleOut;
                                circleOutConfirmCount = 0;
                            }
                        } else {
                            circleOutConfirmCount = 0;
                        }
                    }
                    break;
                    
                case CircleOut:
                    // 角点侧不丢线，非角点侧不丢线，等待非角点侧丢线（离开圆环）
                    if(circleDir == LeftCircle && (lostStatus & 1)){
                        circleEndConfirmCount++;
                        if(circleEndConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleEnd;
                            circleEndConfirmCount = 0;
                        }
                    } else if(circleDir == RightCircle && (lostStatus & 2)){
                        circleEndConfirmCount++;
                        if(circleEndConfirmCount >= CIRCLE_SUBSTATE_CONFIRM_FRAMES){
                            circleState = CircleEnd;
                            circleEndConfirmCount = 0;
                        }
                    } else {
                        circleEndConfirmCount = 0;
                    }
                    break;
                    
                case CircleEnd:
                    // 非角点侧丢线，离开圆环，回到直线
                    // 添加稳定性检查：需要连续多帧确认才退出圆环
                    if((circleDir == LeftCircle && !(lostStatus & 1) && lptsN > 10 && rptsN > 10) ||
                       (circleDir == RightCircle && !(lostStatus & 2) && lptsN > 10 && rptsN > 10)){
                        circleExitConfirmCount++;
                        if(circleExitConfirmCount >= CONFIRM_FRAMES){  // 需要连续5帧确认
                            curState = GoStraight;
                            circleState = CircleNone;
                            circleDir = NoCircle;
                            circleExitConfirmCount = 0;
                            // 状态切换输出在函数开始处统一处理
                        }
                    } else {
                        // 未满足退出条件，重置计数器
                        circleExitConfirmCount = 0;
                    }
                    break;
                    
                default: break;
            }
            break;
            
        default: break;
    }
}
