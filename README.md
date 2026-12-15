# 2027 RoboMini 全向麦轮底盘

STM32F407VE 运行 FreeRTOS。电脑通过 ESP-01S 串口桥接控制底盘，可在同一网页查看四轮速度、调整 PID、设置 PWM 上限和升级主控程序。

## 快速上手

1. 按[主板引脚表](docs/mainboard-pinout.md)核对接线。车头朝向 OLED 和 USB，左前 J3、右前 J2、左后 J4、右后 J1。首次调试时架空并固定底盘。
2. 按下文准备主控固件。先断开两块驱动板的 12 V，保留稳定的主控供电。确认 ESP-01S 已运行 WebSocket 串口桥接固件，串口为 USART2、115200，WebSocket 端口为 81。
3. 在电脑安装 Python 3.11 或更新版本，执行 `python -m pip install aiohttp`。运行 `python tools/remote.py` 或在 Windows 双击 [remote.cmd](tools/remote.cmd)。本机服务只监听回环地址，启动后访问 [RoboMini 遥控页](http://127.0.0.1:18765/)。
4. 电脑与 ESP 在同一局域网。填写实际 ESP 地址，点「连接」。先确认四路 PWM 均为零，再按[无线 PID 调参](docs/wifi-pid.md)验证轮位和反馈方向。遥控页显示的 PWM 是主控指令，实际转动情况要看编码器和轮子。

## 固件构建

使用 CMake 3.22+、Ninja 和 Arm GNU Toolchain。以下命令在仓库根目录执行，生成从 Flash 起始地址启动的普通正式版。

```sh
cmake --preset Release
cmake --build --preset Release
```

产物在 `build/Release/`。默认关闭所有台架测试。普通版适合直接通过 SWD 安装，**刷到已有 OTA 的板子会覆盖引导程序**。需要无线升级时请按 [OTA 说明](docs/ota.md)准备双区固件，首次安装前备份整片 Flash。设备密钥、首装包及包含密钥的备份均须保存在仓库外。

主控上电时 PWM 为零，最大占空比默认 25%。停车后可在网页设置 1%～100%，重启恢复 25%。运动指令超过 350 ms 未续期会停车。未接陀螺仪时仍可使用开环和轮速 PID。

## 源码导航

| 路径 | 职责 |
| --- | --- |
| [Core/Src](Core/Src/) | 硬件初始化、FreeRTOS 任务和 DMA 回调 |
| [Peripherals/Chassis](Peripherals/Chassis/) | 麦轮解算、速度与航向控制、四路输出、编码器、PID 存档 |
| [Peripherals/UART_CMD](Peripherals/UART_CMD/) | 串口命令解析和发送队列 |
| [Peripherals/Gyro](Peripherals/Gyro/) 和 [OLED](Peripherals/OLED/) | CY-Z 数据采集和板载显示 |
| [Peripherals/OTA](Peripherals/OTA/) | 引导、双区镜像校验和升级协议 |
| [tools](tools/) | 浏览器界面、本机服务和无线升级客户端 |
| [tests](tests/) | 主机侧控制算法、Flash 存档和升级测试 |

## 独立台架测试

仅在专用构建目录启用。三种选项互斥，OTA 构建拒绝开启它们。

- `ROBOMINI_AUTO_WHEEL_TEST` 上电约 3 秒后四轮持续输出 25%。
- `ROBOMINI_J4_TEST` 提供仅左后轮的手动点动。
- `ROBOMINI_J4_LOOP` 及单独的 `j4_minimal` 目标用于左后轮自动测试。自动测试可能在复位后自行转动，请提前断开动力电源，不能依赖网页停车。
