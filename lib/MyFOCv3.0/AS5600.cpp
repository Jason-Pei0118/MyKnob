#include <Arduino.h>
#include "AS5600.h"

#define _2PI 6.28318530718f

AS5600::AS5600(uint8_t address)
{
    _address = address;
}

void AS5600::begin()
{
    Wire.begin(21, 22);               // ESP32 默认的 SDA 和 SCL 引脚
    Wire.setClock(400000);            // 设置 I²C 时钟频率为 400kHz
    delay(100);                       // 稍等片刻，确保通信准备好
    getAngleInRadians();
    delayMicroseconds(1);
    vel_angle_prev = getAngleInRadians();
    vel_angle_prev_ts = micros();
    delay(1);
    getAngleInRadians();
    delayMicroseconds(1);
    angle_prev = getAngleInRadians(); // 初始化之前的角度
    last_time = micros();             // 初始化上次更新时间
}

int AS5600::readAngle()
{
    Wire.beginTransmission(_address);
    Wire.write(_angleRegisterMSB); // 请求高字节数据
    Wire.endTransmission(false);   // 不停止通信，准备接收数据

    // 请求 2 个字节的数据（高字节和低字节）
    Wire.requestFrom(_address, (uint8_t)2);

    // 等待直到接收到数据
    while (Wire.available() < 2)
        ;

    byte highByte = Wire.read();
    byte lowByte = Wire.read();

    // 将高字节和低字节组合成 12 位角度数据
    int angle = (highByte << 8) | lowByte;

    return angle; // 返回原始计数值
}

float AS5600::getAngleInDegrees()
{
    int angle = readAngle();
    return (angle / 4095.0) * 360.0; // 将原始计数值转换为角度（0 到 360 度）
}

float AS5600::getAngleInRadians()
{
    int angle = readAngle();
    return (angle / 4095.0) * 2.0 * PI; // 将原始计数值转换为弧度（0 到 2π 之间）
}

void AS5600::Sensor_update()
{
    float val = getAngleInRadians();
    angle_prev_ts = micros();
    float d_angle = val - angle_prev;
    // 圈数检测
    if (abs(d_angle) > (0.8f * _2PI))
        full_rotations += (d_angle > 0) ? -1 : 1;
    angle_prev = val;
}

float AS5600::getMechanicalAngle()
{
    return angle_prev;
}

float AS5600::getAngle()
{
    return (float)full_rotations * _2PI + angle_prev;
}

float AS5600::getVelocity()
{
    // 计算采样时间
    float Ts = (angle_prev_ts - vel_angle_prev_ts) * 1e-6;
    // 快速修复奇怪的情况（微溢出）
    if (Ts <= 0)
        Ts = 1e-3f;
    // 速度计算
    float vel = ((float)(full_rotations - vel_full_rotations) * _2PI + (angle_prev - vel_angle_prev)) / Ts;
    // 保存变量以待将来使用
    vel_angle_prev = angle_prev;
    vel_full_rotations = full_rotations;
    vel_angle_prev_ts = angle_prev_ts;
    return vel;
}

