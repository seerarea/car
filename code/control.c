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
    return (lptVFound()&&VId[0]<37) && (lostStatus&1)==0 && (lostStatus&2)==0 && (!rptVFound()) && (!rptLFound());
}
inline uint8 rCircleFound(){
    return (rptVFound()&&VId[1]<37) && (lostStatus&1)==0 && (lostStatus&2)==0 && (!lptVFound()) && (!lptLFound());
}
inline uint8 crossFound(){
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
#define CURVE_LATER (0.1)
#define STRAIGHT_LATER (0.1)
#define CIRCLE_LATER (0.1)

void updState(){
    getTrackState();
    // 这部分代码是灵魂！如何切换状态，请想清楚！！
    switch(curState){
        case StopCar: // stopCar 由camera.c中设置
            system_delay_ms(100);
            targetV=0;
            break;
        case GoStraight:
            targetV=STRAIGHT_DEFAULT; // 直线加速
            // 占位代码，待实现
            break;
        case GoCurve:
            targetV=CURVE_DEFAULT; // 曲线减速
            // 占位代码，待实现
            break;
        case GoCross:   // 这里到GoCrossMid的状态切换在camera.c中完成
            targetV=CROSS_SPEED;
            // 占位代码，待实现
            break;
        case GoCrossMid:
            targetV=CROSS_MID_SPEED;
            // 占位代码，待实现
            break;
        case GoCrossAfter:
            targetV=CROSS_MID_SPEED;
            // 占位代码，待实现
            break;
        case GoUpRamp:
            targetV=UP_RAMP_SPEED; // 上坡加速
            // 占位代码，待实现
            break;
        case GoRamp:
            targetV=RAMP_SPEED;
            // 占位代码，待实现
            break;
        case GoDownRamp:
            targetV=DOWN_RAMP_SPEED; // 下坡减速
            // 占位代码，待实现
            break;
        case GoCircle:
            targetV=CIR_SPEED; // 圆环中速
            switch(circleState){
                case CircleFound:
                    // 占位代码，待实现
                    break;
                case CirclePre:
                    // 占位代码，待实现
                    break;
                case CircleIn:
                    // 占位代码，待实现
                    break;
                case CircleRunPre:
                    // 占位代码，待实现
                    break;
                case CircleRun:
                    // 占位代码，待实现
                    break;
                case CircleOutFound:
                    // 占位代码，待实现
                    break;
                case CircleOutPre:
                    // 占位代码，待实现
                    break;
                case CircleOut:
                    // 占位代码，待实现
                    break;
                case CircleEnd:
                    // 占位代码，待实现
                    break;
                default: break;
            }
            break;
        default: break;
    }
}
