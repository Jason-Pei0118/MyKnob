# 智能旋钮项目

## 项目简介
本项目是基于FOC（Field Oriented Control）无刷电机控制的智能旋钮，旨在实现高精度、低噪音的电机控制。该项目在灯哥的开源项目基础上进行了修改，适配了VS Code的PlatformIO平台，并使用了ESP32-C3单片机。

## 项目结构
```
platformio.ini
include/
	README
lib/
	README
	MyFOCv3.0/
		AS5600.cpp
		AS5600.h
		lowpass_filter.cpp
		lowpass_filter.h
		MyFOC.cpp
		MyFOC.h
		pid.cpp
		pid.h
src/
	main.cpp
test/
	README
```

### 主要文件说明
- **platformio.ini**: PlatformIO的配置文件。
- **include/**: 包含项目的头文件。
- **lib/**: 存放项目的库文件，包括FOC算法相关的实现。
- **src/**: 主程序代码。
- **test/**: 测试相关的代码。

## 使用说明
1. 安装VS Code和PlatformIO插件。
2. 克隆本项目到本地。
3. 使用ESP32-C3单片机进行硬件连接。
4. 在VS Code中打开项目，使用PlatformIO进行编译和烧录。

## 参考
本项目基于灯哥的开源项目进行修改，原项目地址：[灯哥开源项目](https://github.com/ToanTech/DengFOC_Lib)。
