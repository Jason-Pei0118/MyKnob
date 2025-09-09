#ifndef AS5600_H
#define AS5600_H

#include <Wire.h>

class AS5600
{
public:
    AS5600(uint8_t address = 0x36); // 默认地址为 0x36
    void begin();                   // 初始化 I²C 总线
    int readAngle();                // 读取原始角度数据
    void Sensor_update();
    float getAngleInDegrees();      // 获取角度（0 到 360 度）
    float getAngleInRadians();      // 获取角度（弧度制）
    float getAngle();               // 获取角度并考虑旋转圈数
    float getVelocity();               // 获取角速度（单位：弧度/秒）
    float getMechanicalAngle();

private:
    uint8_t _address;                       // I²C 地址
    const uint8_t _angleRegisterMSB = 0x0C; // 角度寄存器的高字节地址
    unsigned long last_time = 0;            // 上次获取角度的时间
    float angle_prev = 0;                   // 上次读取的角度值
    long angle_prev_ts = 0;                 // 上次调用 getAngle 的时间戳
    float vel_angle_prev = 0;               // 最后一次调用 getVelocity 时的角度
    long vel_angle_prev_ts = 0;             // 最后速度计算时间戳
    int32_t full_rotations = 0;             // 用于跟踪旋转的圈数
    int32_t vel_full_rotations = 0;         // 用于速度计算的先前完整旋转圈数
};

#endif