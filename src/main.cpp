#include<Arduino.h>
#include "MyFOC.h"

    MyFOC motor;

int Sensor_DIR = -1; // 传感器方向
int Motor_PP = 7;    // 电机极对数

volatile int currentMode = 0; // 当前模式：0-棘轮，1-边界，2-阻尼

// --------------------
// 模式0：棘轮模式
// --------------------
float Kp_ratchet = 4.0;
// 每一档的角度（45°，以弧度表示）
const float ratchetStep = 45 * 3.1415926 / 180.0;

// --------------------
// 模式1：边界模式
// --------------------
float kp_pos1_boundary = 4; // 超出边界时角度修正的比例系数
float angle_range = 90;     // 边界总范围（单位：°）
float zero_angle = 0;       // 初始化时获取当前角度作为零点

// --------------------
// 模式2：阻尼模式
// --------------------
float kp_damping = 0.5; // 阻尼模式P值

void setup()
{
  Serial.begin(115200);
  motor.begin(12.6); // 设定驱动器供电电压
  motor.alignSensor(Motor_PP, Sensor_DIR);
  delay(10000);
}

void loop()
{
  // 检查串口是否有数据，通过读取字符切换模式
  if (Serial.available() > 0)
  {
    char ch = Serial.read();
    if (ch >= '0' && ch <= '2')
    {
      currentMode = ch - '0';
      Serial.print("Mode changed to: ");
      Serial.println(currentMode);
      if (currentMode == 1)
      {
        // 切换到边界模式时重新记录零点（根据需要可选）
        zero_angle = motor.getAngle();
      }
    }
    // 清空缓冲区中的剩余字符
    while (Serial.available() > 0)
    {
      Serial.read();
    }
  }

  motor.runFOC();

  // 根据当前模式选择不同的控制策略
  switch (currentMode)
  {
  case 0:
  { // 模式0：棘轮模式（离散吸附到每个45°档位）
    float target = round(motor.getAngle() / ratchetStep) * ratchetStep;
    motor.MFOC_M0_setTorque(Kp_ratchet * (target - motor.getAngle()));
    break;
  }
  case 1:
  { // 模式1：边界模式（在预设边界范围内自由旋转，超出边界则施加纠正力矩）
    float angle = motor.getAngle();
    // 计算边界范围（转换为弧度，半范围）
    float halfRangeDeg = angle_range / 2.0;
    float limit_range = halfRangeDeg / 360.0 * 6.28318530718;
    float L1 = zero_angle + limit_range;
    float L2 = zero_angle - limit_range;

    if (angle > L2 && angle < L1)
    {
      // 边界范围内，无力矩（自由状态）
      motor.MFOC_M0_setTorque(0);
    }
    else
    {
      // 超出边界时，按比例施加纠正力矩
      if (angle < L2)
        motor.MFOC_M0_setTorque(kp_pos1_boundary * (L2 - angle));
      if (angle > L1)
        motor.MFOC_M0_setTorque(kp_pos1_boundary * (L1 - angle));
    }
    break;
  }
  case 2:
  { // 模式2：阻尼模式（通过负反馈抑制电机速度，实现阻尼效果）
    // 负反馈电机当前速度，起到阻尼作用
    motor.MFOC_M0_setTorque(-kp_damping * (-1 * motor.getVelocity()));
    break;
  }
  default:
    // 其他情况不做操作
    break;
  }
}