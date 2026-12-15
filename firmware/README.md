# FOC 关节伺服固件

适用板卡：CP2624 V02 关节驱动板（STM32G473CET6）。
配套上位机：`../host/qt`（JointConsole）。协议细节见 [PROTOCOL.md](PROTOCOL.md)（串口、RS485）和 [CANOPEN.md](CANOPEN.md)（CAN）。

固件版本 `FWVER = 0x00030000`（196608，即 3.0）。

## 常用命令

| 做什么 | 命令 | 结果 |
|---|---|---|
| 编译 | `make` | 生成 `build/foc_joint.elf` / `.hex` / `.bin`，并打印大小 |
| 单元测试（PC） | `make test` | 编译并运行 `tests/`，最后一行为 `TOTAL ... 0 failures` |
| 带内存检查的测试 | `make test SANITIZE=1` | 同上，加 ASan/UBSan（需要 libasan、libubsan） |
| 烧录 | `make flash` | J-Link SWD + OpenOCD，`program build/foc_joint.elf verify reset` |
| 清理 | `make clean` | 删除 `build/` |

需要的工具：`arm-none-eabi-gcc`、`make`、`gcc`、`openocd`。

`make flash` 只擦写镜像覆盖到的 bank 1 页，**不会整片擦除**；bank 2 的参数、校准、位置和保留页都不会被动。

## 硬件对照

| 功能 | 引脚 / 外设 | 说明 |
|---|---|---|
| 时钟 | HSI16 → PLL 150 MHz | 无外部晶振 |
| 三相 PWM | TIM1 CH1/2/3 = PA8/PA9/PA10，CH1N/2N/3N = PA7/PB0/PB1 | 20 kHz 中心对齐，死区 1 µs，接 EG2124A |
| 过流硬件保护 | PB10（TIM1_BKIN） | 3 路 LMV331 比较器，约 50 A 动作 |
| 相电流 | PA6（ADC2_IN3）、PA1（ADC1_IN2）、PA4（ADC2_IN17） | 0.5 mΩ 采样电阻，放大 50 倍，25 mV/A |
| 母线电压 | PA0（ADC1_IN1） | 56 k / 2.4 k 分压 |
| 12 V 监测 | PA2（ADC1_IN3） | 5.1 k / 1 k 分压 |
| MOS 温度 | PB11（ADC） | 10 k B3950 NTC |
| 电机温度 | PB2（ADC） | 外接 NTC，只显示不保护 |
| 编码器 | SPI2：PB12 NSS、PB13 SCK、PB14 MISO、PB15 MOSI | MT6816，14 位（16384/圈） |
| H1 调试串口 | USART1：PB6 TX、PB7 RX | 115200 8N1，文本行 |
| RS485 | USART2：PB3 TX、PB4 RX，PB5 控制方向 | 115200 8N1，帧格式，节点 1 |
| CAN | FDCAN1：PA11 RX、PA12 TX，PA3 → STB | 经典 CAN 2.0A，500 kbit/s，CANopen / CiA 402，节点 1 |
| SWD | H2：SWCLK、SWDIO、NRST | 烧录与调试 |

## 电机型号

上电后必须先发 `MOTOR n` 确认型号，否则电机不会转。

| MTYPE | 上位机显示 | 电机 | 减速比 | 极对数 | 线电阻 | 线电感 | 额定转速 | PERF=1 最高转速 |
|---|---|---|---|---|---|---|---|---|
| 1 | 100-6 | UE9017 | 6 | 21 | 0.369 Ω | 0.148 mH | 2500 rpm | 3020 rpm |
| 2 | 100-36 | UE9017 | 36 | 21 | 0.369 Ω | 0.148 mH | 2500 rpm | 3020 rpm |
| 3 | 86-6 | UE6815 | 6 | 13 | 1.1 Ω | 0.5 mH | 2500 rpm | 3570 rpm |
| 4 | 86-36 | UE6815 | 36 | 13 | 1.1 Ω | 0.5 mH | 2500 rpm | 3570 rpm |

转速都是电机侧。电流上限是电机的满值（IMAX：100 系列 40 A，86 系列 21 A；ICC/ICP 可调 0.2 A 到这个值，默认就是这个值），所有模式都按 ICC/ICP 限流（SPEED、POSITION、IFSPEED、摆臂）。超过额定电流（100 系列约 17 A，86 系列约 7 A）电机会发热，只能短时间运行。

## Flash 布局

| 地址 | 页（bank 2） | 内容 |
|---|---|---|
| 0x08000000–0x0803FFFF | bank 1 | 程序（链接脚本限制在此范围） |
| 0x0807A000–0x0807AFFF | 116–117 | 旧固件的位置记录，现在不读写（位置每次上电从 0 开始） |
| 0x0807B000–0x0807BFFF | 118–119 | 运行参数（两份轮换） |
| 0x0807C000–0x0807CFFF | 120–121 | 电角度校准（两份轮换） |
| 0x0807D000–0x0807FFFF | 122–127 | robot_joint3 旧数据，保留，固件从不读写 |

每条存储记录都带魔数、版本、序号、CRC32 和提交标记，任何一项不对就当作“没有保存”。

## 安全规则

| 规则 | 实现 |
|---|---|
| 上电 PWM 关闭 | 主输出（MOE）在确认型号并收到运动命令前一直关闭 |
| 复位后必须重新确认型号 | 每次复位 `MCONF=0`，`MOTOR n` 之后才允许运动 |
| STOP 随时有效 | H1、RS485、CAN 0x2020 任一口发 STOP 立即关 PWM，CAN 驱动回到 Switch On Disabled |
| 读数据、改参数不会让电机转 | 参数类命令都要求停机状态，且本身不开 PWM |
| 同一时间只有一个口控制运动 | CAN 驱动处于 Ready to Switch On 及以上时，H1 / RS485 运动命令回 `ERR CAN OWNS CONTROL`；CAN 0x2020 不接受运动命令 |
| 通信看门狗 | 串口控制 1.5 s 没有命令、CAN 在 Operation Enabled 期间超过 0x2003（默认 300 ms）没有控制字，就报通信故障并停机 |
| 硬件看门狗 | IWDG 约 2 s，主循环或电流环中断停住就复位 |

## 目录

| 路径 | 内容 |
|---|---|
| `src/main.c` | 时钟、串口、RS485、CAN 接口、命令处理、上电校准流程 |
| `src/motor_control.c` | FOC 电流环、速度环、位置环、保护、存储接入 |
| `src/joint_command.c` | 文本命令解析（三个通信口共用） |
| `src/joint_rs485.c` | RS485 帧编解码（上位机测试也会编译它） |
| `src/joint_can.c` | CANopen / CiA 402 协议栈，纯 C（上位机测试也会编译它） |
| `src/fdcan_transport.c` | FDCAN1 经典 CAN 收发、过滤器 |
| `foc_joint.eds` | CiA 306 EDS，CANopen 工具导入用 |
| `src/*_store.c`、`src/calibration_flash.c` | 参数 / 校准 / 摆臂存储与 Flash 驱动（`position_store.c` 已不用） |
| `include/flash_layout.h` | 存储页地址 |
| `linker/stm32g473ce_bank1.ld` | 链接脚本 |
| `tests/` | PC 单元测试 |
