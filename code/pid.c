/*
 * pid.c
 *
 *  Created on: 2024年11月2日
 *      Author: peril
 */
#include "pid.h"
PIDObject newPid(float kp,float ki,float kd,float current,float target,float time,float IMAX,PIDType pidType){
    float curTime=time;
    return (PIDObject){IMAX,kp,ki,kd,current,target,0,0,0,curTime,curTime,pidType};
}
void initPid(PIDObject *obj,float kp, float ki,float kd,float current,float target,float time,float IMAX,PIDType pidType){
    *obj=newPid(kp,ki,kd,current,target,time,IMAX,pidType);
}
void setP(PIDObject *obj,float kp){obj->kp=kp;}
void setI(PIDObject *obj,float ki){obj->ki=ki;}
void setD(PIDObject *obj,float kd){obj->kd=kd;}
void setTarget(PIDObject *obj,float target){obj->tar=target;}
void setIMAX(PIDObject *obj,float IMAX){obj->IMAX=IMAX;} // dangerous method
void clearAll(PIDObject *obj,float time){
    obj->intErr=0; obj->output=0; obj->lastErr=0; obj->lastTime=obj->beginTime=time;
}
float update(PIDObject *obj,float curVal,float time){
    // 考的就是这个
    float err = obj->tar - curVal;
    float dt = time - obj->lastTime;
    if(dt <= 0) dt = 0.001; // 防止除零
    
    if(obj->pidType == posPID) {
        // 位置式PID
        obj->intErr += err * dt;
        if(obj->intErr > obj->IMAX) obj->intErr = obj->IMAX;
        if(obj->intErr < -obj->IMAX) obj->intErr = -obj->IMAX;
        float dErr = (err - obj->lastErr) / dt;
        obj->output = obj->kp * err + obj->ki * obj->intErr + obj->kd * dErr;
    } else {
        // 增量式PID
        float dErr = (err - obj->lastErr) / dt;
        float dOutput = obj->kp * (err - obj->lastErr) + obj->ki * err * dt + obj->kd * dErr;
        obj->output += dOutput;
    }
    
    obj->lastErr = err;
    obj->lastTime = time;
    return obj->output;
}
float getOutput(PIDObject *obj){return obj->output;} // don't need to use this
