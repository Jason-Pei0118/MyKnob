#ifndef MYFOC_H
#define MYFOC_H

#include <Arduino.h>
#include <Wire.h>
#include <AS5600.h> // 引入刚才创建的 AS5600 库
#include <pid.h>
#include <lowpass_filter.h>

#define _PI 3.14159265359f
#define _PI_2 1.57079632679f
#define _PI_3 1.0471975512f
#define _3PI_2 4.71238898038f

#define _SQRT3 1.73205080757f
#define _SQRT3_2 0.86602540378f
#define _1_SQRT3 0.57735026919f
#define _2_SQRT3 1.15470053838f

class MyFOC
{
public:
    MyFOC();
    void begin(float power_supply);
    void setTorque(float Uq, float angle_el);
    void alignSensor(int _PP, int _DIR);
    float getAngle();
    float serial_motor_target();
    float _electricalAngle();
    float getVelocity();
    String serialReceiveUserCommand();
    void runFOC();
    // PID
    void MFOC_M0_SET_ANGLE_PID(float P, float I, float D, float ramp);
    void MFOC_M0_SET_VEL_PID(float P, float I, float D, float ramp);
    float MFOC_M0_VEL_PID(float error);
    float MFOC_M0_ANGLE_PID(float error);
    // 接口函数
    void MFOC_M0_set_Velocity_Angle(float Target);
    void MFOC_M0_setVelocity(float Target);
    void MFOC_M0_set_Force_Angle(float Target);
    void MFOC_M0_setTorque(float Target);

private:
    AS5600 encoder;
    LowPassFilter M0_Vel_Flt;    // 低通滤波对象
    PIDController vel_loop_M0;   // 速度环 PID 控制器
    PIDController angle_loop_M0; // 角度环 PID 控制器
    float voltage_power_supply;
    float Ualpha, Ubeta, Ua, Ub, Uc;
    float zero_electric_angle;
    int PP, DIR;
    int pwmA, pwmB, pwmC, enable_pin;
    


    float _normalizeAngle(float angle);
    void setPwm(float Ua, float Ub, float Uc);
    
};

#endif