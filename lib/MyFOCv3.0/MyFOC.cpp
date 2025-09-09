#include "MyFOC.h"



MyFOC::MyFOC() : Ualpha(0), Ubeta(0), Ua(0), Ub(0), Uc(0), zero_electric_angle(0), PP(1), DIR(-1),
                 pwmA(32), pwmB(33), pwmC(25), enable_pin(12), voltage_power_supply(0), M0_Vel_Flt(0.1), vel_loop_M0(2, 0, 0, 100000, voltage_power_supply / 2), angle_loop_M0(2, 0, 0, 100000, 100) {}

//=================PID 设置函数=================
// 速度PID
void MyFOC::MFOC_M0_SET_VEL_PID(float P, float I, float D, float ramp) // M0角度环PID设置
{
    vel_loop_M0.P = P;
    vel_loop_M0.I = I;
    vel_loop_M0.D = D;
    vel_loop_M0.output_ramp = ramp;
}
// 角度PID
void MyFOC::MFOC_M0_SET_ANGLE_PID(float P, float I, float D, float ramp) // M0角度环PID设置
{
    angle_loop_M0.P = P;
    angle_loop_M0.I = I;
    angle_loop_M0.D = D;
    angle_loop_M0.output_ramp = ramp;
}

// M0速度PID接口
float MyFOC::MFOC_M0_VEL_PID(float error) // M0速度环
{
    return vel_loop_M0(error);
}

// M0角度PID接口
float MyFOC::MFOC_M0_ANGLE_PID(float error)
{
    return angle_loop_M0(error);
}

float _constrain(float amt, float low, float high)
{
    return (amt < low) ? low : ((amt > high) ? high : amt);
}

// 归一化角度到 [0,2PI]
float MyFOC::_normalizeAngle(float angle)
{
    float a = fmod(angle, 2 * PI);
    return a >= 0 ? a : (a + 2 * PI);
}

void MyFOC::setPwm(float Ua, float Ub, float Uc)
{
    // 计算占空比
    float dc_a = _constrain(Ua / voltage_power_supply, 0.0f, 1.0f);
    float dc_b = _constrain(Ub / voltage_power_supply, 0.0f, 1.0f);
    float dc_c = _constrain(Uc / voltage_power_supply, 0.0f, 1.0f);

    // 写入PWM到PWM 0 1 2 通道
    ledcWrite(0, dc_a * 255);
    ledcWrite(1, dc_b * 255);
    ledcWrite(2, dc_c * 255);
}

void MyFOC::setTorque(float Uq, float angle_el)
{
    encoder.Sensor_update();
    // Uq = _constrain(Uq, -voltage_power_supply / 2, voltage_power_supply / 2);
    // float Ud = 0;
    // angle_el = _normalizeAngle(angle_el + zero_electric_angle);

    // // 帕克逆变换
    // Ualpha = -Uq * sin(angle_el);
    // Ubeta = Uq * cos(angle_el);

    // // 克拉克逆变换
    // Ua = Ualpha + voltage_power_supply / 2;
    // Ub = (sqrt(3) * Ubeta - Ualpha) / 2 + voltage_power_supply / 2;
    // Uc = (-Ualpha - sqrt(3) * Ubeta) / 2 + voltage_power_supply / 2;
    // setPwm(Ua, Ub, Uc);

    if (Uq < 0)
        angle_el += _PI;
    Uq = abs(Uq);

    angle_el = _normalizeAngle(angle_el + _PI_2);
    int sector = floor(angle_el / _PI_3) + 1;
    // calculate the duty cycles
    float T1 = _SQRT3 * sin(sector * _PI_3 - angle_el) * Uq / voltage_power_supply;
    float T2 = _SQRT3 * sin(angle_el - (sector - 1.0) * _PI_3) * Uq / voltage_power_supply;
    float T0 = 1 - T1 - T2;

    float Ta, Tb, Tc;
    switch (sector)
    {
    case 1:
        Ta = T1 + T2 + T0 / 2;
        Tb = T2 + T0 / 2;
        Tc = T0 / 2;
        break;
    case 2:
        Ta = T1 + T0 / 2;
        Tb = T1 + T2 + T0 / 2;
        Tc = T0 / 2;
        break;
    case 3:
        Ta = T0 / 2;
        Tb = T1 + T2 + T0 / 2;
        Tc = T2 + T0 / 2;
        break;
    case 4:
        Ta = T0 / 2;
        Tb = T1 + T0 / 2;
        Tc = T1 + T2 + T0 / 2;
        break;
    case 5:
        Ta = T2 + T0 / 2;
        Tb = T0 / 2;
        Tc = T1 + T2 + T0 / 2;
        break;
    case 6:
        Ta = T1 + T2 + T0 / 2;
        Tb = T0 / 2;
        Tc = T1 + T0 / 2;
        break;
    default:
        Ta = 0;
        Tb = 0;
        Tc = 0;
    }

    float Ua = Ta * voltage_power_supply;
    float Ub = Tb * voltage_power_supply;
    float Uc = Tc * voltage_power_supply;

    setPwm(Ua, Ub, Uc);
}

void MyFOC::begin(float power_supply)
{
    voltage_power_supply = power_supply;
    pinMode(pwmA, OUTPUT);
    pinMode(pwmB, OUTPUT);
    pinMode(pwmC, OUTPUT);
    pinMode(enable_pin, OUTPUT);
    digitalWrite(enable_pin, HIGH);
    ledcSetup(0, 30000, 8);
    ledcSetup(1, 30000, 8);
    ledcSetup(2, 30000, 8);
    ledcAttachPin(pwmA, 0);
    ledcAttachPin(pwmB, 1);
    ledcAttachPin(pwmC, 2);
    Serial.println("完成PWM初始化设置");
    encoder.begin();

    //PID加载
    vel_loop_M0 = PIDController(2, 0, 0, 100000, voltage_power_supply / 2);
}


float MyFOC::_electricalAngle()
{
    return _normalizeAngle((float)(DIR * PP) * encoder.getAngleInRadians() - zero_electric_angle);
}

void MyFOC::alignSensor(int _PP, int _DIR)
{
    PP = _PP;
    DIR = _DIR;
    setTorque(3, 4.71238898038f); // 设置为三分之二PI
    delay(3000);
    zero_electric_angle = _electricalAngle();
    setTorque(0, 4.71238898038f);
    Serial.print("0电角度：");
    Serial.println(zero_electric_angle);
}

float MyFOC::getAngle()
{
    return encoder.getAngle();
}

// 有滤波获取速度
float MyFOC::getVelocity()
{
    float vel_M0_ori = encoder.getVelocity();
    float vel_M0_flit = M0_Vel_Flt(DIR * vel_M0_ori);
    return vel_M0_flit;
}

float motor_target;
int commaPosition;
String MyFOC::serialReceiveUserCommand()
{
    static String received_chars;
    String command = "";

    while (Serial.available())
    {
        char inChar = (char)Serial.read();
        received_chars += inChar;

        if (inChar == '\n')
        {
            command = received_chars;
            commaPosition = command.indexOf('\n');
            if (commaPosition != -1)
            {
                motor_target = command.substring(0, commaPosition).toDouble();
                Serial.println(motor_target);
            }
            received_chars = "";
        }
    }
    return command;
}

float MyFOC::serial_motor_target()
{
    return motor_target;
}

//================简易接口函数================
void MyFOC::MFOC_M0_set_Velocity_Angle(float Target)
{
    setTorque(MFOC_M0_VEL_PID(MFOC_M0_ANGLE_PID((Target - getAngle()) * 180 / PI)), _electricalAngle()); // 角度闭环
}

void MyFOC::MFOC_M0_setVelocity(float Target)
{
    setTorque(MFOC_M0_VEL_PID((serial_motor_target() - getVelocity()) * 180 / PI), _electricalAngle()); // 速度闭环
}

void MyFOC::MFOC_M0_set_Force_Angle(float Target) // 力位
{
    setTorque(MFOC_M0_ANGLE_PID((Target - getAngle()) * 180 / PI), _electricalAngle());
}

void MyFOC::MFOC_M0_setTorque(float Target)
{
    setTorque(Target, _electricalAngle());
}

void MyFOC::runFOC()
{
    encoder.Sensor_update();
}