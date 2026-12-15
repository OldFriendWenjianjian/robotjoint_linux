# JointConsole（关节控制台）· Linux

Qt 6 Widgets / C++17 上位机。界面设计稿为 `forms/mainwindow.ui`，控件 objectName 即事件绑定名，修改界面时保留。

## 构建

| 项目 | 内容 |
| --- | --- |
| 系统 | Fedora 45（KDE Wayland），系统 Qt 6.11 |
| 依赖 | `sudo dnf install gcc-c++ cmake ninja-build qt6-qtbase-devel qt6-qtserialport-devel qt6-qtsvg-devel` |
| 构建 | `cmake -S host/qt -B host/qt/build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build host/qt/build` |
| 测试 | `ctest --test-dir host/qt/build --output-on-failure` |

`protocol_and_session` 和 `canopen_end_to_end` 两项测试直接编译 `firmware/src/joint_rs485.c`、`joint_can.c`。`canopen_end_to_end` 还要求 `firmware/include/joint_can.h` 含 `JOINT_CAN_API_VERSION 3U`；条件不满足时 CMake 给出警告并跳过。`canopen_session` 用模拟关节测试 CiA 402 会话，不依赖固件源码。

## 运行

| 用途 | 命令 |
| --- | --- |
| 正常运行 | `host/qt/build/JointConsole` |
| 演示数据（不打开串口） | `host/qt/build/JointConsole --demo` |
| 截图 | `QT_QPA_PLATFORM=offscreen host/qt/build/JointConsole --screenshot shot.png --window-size 1060x720` |
| 命令行链路检查 | `host/qt/build/joint_link_check --port /dev/ttyUSB0 --transport rs485 --node 1 --seconds 30 --output /tmp/link.json` |

串口设备属于 `dialout` 组。当前用户须在该组内：`sudo usermod -aG dialout $USER`，然后注销并重新登录。界面右上角“驱动检查”列出识别到的适配器（PL2303 / CH340 / CP210x / FTDI / CANable2）、内核驱动和当前用户能否读写，不修改系统。

设置保存在 `~/.config/Huayan/JointConsole.conf`，通信记录在 `~/.local/share/Huayan/JointConsole/logs/`。

## 三种接口

| 接口 | 适配器 | 参数 | 地址 |
| --- | --- | --- | --- |
| CAN | CANable2（slcan 固件，`/dev/ttyACM*`） | 经典 CAN 500 kbit/s，CANopen / CiA 402（`firmware/CANOPEN.md`） | 节点 1～127 |
| RS485 | USB 转 RS485（如 PL2303，`/dev/ttyUSB*`） | 115200 · 8N1，帧 `A5 5A` + CRC16 | 1～247 |
| 串口 | H1 UART，3.3 V TTL（PB6 TX、PB7 RX，共地） | 115200 · 8N1，ASCII 命令 | 无 |

三种接口共用身份、遥测、参数和命令回读。连接、读取、配置下载都不会启动电机；运动命令超时不重发。位置单位为电机轴 Count（16384 / 转），速度为电机轴 rpm；传动比只用于输出轴显示。

## 摆臂页

控制区第三页“摆臂控制”，按 `firmware/ARM.md` 实现。固件 INFO 的 CAPS 含 `ARM` 时才可操作，否则整页禁用；旧固件没有 ARM 字段也能正常连接。角度为输出轴角度，0° 是摆臂自然下垂。

| 控件 | 作用 | 发送的命令 |
| --- | --- | --- |
| 重物质量（kg）、重物距转轴（mm） | 摆臂控制器没运行时可改（TELEM `ARMBR` 不是 2），保存在本机设置（`arm/grams`、`arm/millimeters`） | 连接后摆臂控制器没运行、且与设备当前重物不同时自动发一次 `ARMLOAD g mm` |
| 一键校准 | 先弹确认框“摆臂会自己转一整圈，确认周围没有障碍？”，确认后校准；校准失败（摆臂停在底部、桥臂开着，`ARMST=4`）后可直接再点 | 停机时 `ARMLOAD g mm` 再 `ARMCAL`；校准失败后只发 `ARMCAL` |
| 目标角度（−360.000～360.000°）+ 移动 / 回车 | 移动到目标并刹车保持；要求 `ARMOK=1`（含没校准过、由别的重物推算的 `ARMN=0`） | 先补发改过的 `ARMLOAD`（控制器没运行时）/ `ARMCFG`（校准中除外），再 `ARM mdeg` |
| 摆动范围（两个角度，默认 −30° / 30°）+ 摆动 | 在两个角度间来回摆动（先到第一个），直到刹车、STOP、新的移动或校准；可用条件同“移动”；角度保存在本机设置（`arm/swingA`、`arm/swingB`） | 同“移动”先补发 `ARMLOAD` / `ARMCFG`，再 `ARMSWING a b`（mdeg）；摆动中 TELEM `ARMSW=1`、`ARMST=2` |
| 刹车 | 原地刹车保持（移动或摆动中按减速度刹停） | `ARMHOLD` |
| 最高速度（°/s，10～360，默认 180，另受 RMAX ÷ GEAR 限制） | 校准中以外都可改（保持、摆动中也可以），点“移动”/“摆动”时生效 | `ARMCFG vmax acc dec cur down dump`：acc / dec 取 PARAMS `ARMACC ARMDEC`（读不到用 1500 3000），cur 取 `ARMIMAX`（电机允许的最大电流，读不到用 10000），down = vmax，dump 取“泄放功率” |
| 泄放功率（W，0～2000，默认 0） | 电源外接泄放负载能吸收的功率，0 = 没有；校准中以外都可改，保存在本机设置（`arm/dump`） | `ARMCFG` 第 6 个值；PARAMS 的 `ARMVMAX`、`ARMVDN`、`ARMDUMP`、`ARMCUR`（应等于 `ARMIMAX`）与之不符时先补发 `ARMCFG` |

实时显示：校准状态（未校准 / 校准中进度 / 已校准 / 校准失败：参数不符、电流不足、转不动、已中止、数据不足）、当前角度、摆臂状态（关闭 / 校准中 / 移动中 / 摆动 / 刹车保持 / 刹车下放）、上次停位误差、到位用时、当前重物已学习次数。固件拒绝时（如 `ERR ARM NOT CALIBRATED`、`ERR ARM CURRENT`、`ERR CAN OWNS CONTROL`）在底部状态行显示原因，原文进通信记录。

底部“电机失能 / STOP”照常可用。摆臂运行时 STOP 回 `OK STOP ARM BRAKE`：固件用电子阻尼刹车把摆臂慢慢放下，停稳后才关 PWM。期间 TELEM `ARMBR=1`、`ARMST=0`，摆臂状态和顶部电机状态显示“刹车下放”；此时可以再点“移动”或“刹车”接住摆臂，一键校准要等放下后。转不动、超速会锁故障并同样刹车下放。

CAN 下摆臂命令全部经 0x2020 文本通道发送，不走 CiA 402。摆臂控制器运行期间（TELEM `ARMBR=2`，包括校准失败停在底部和持续数分钟的摆动 `ARMSW=1`；旧固件按 `ARMST` 1～3），上位机每 200 ms 快速 SDO 读一次 0x2021，防止固件 1.5 s 看门狗停机；刹车下放不需要保活。此时 STOP 先经 0x2020 发文本 `STOP`（按下 STOP 时摆臂命令还没收到应答也一样），未确认则退回 NMT 停止。CAN 下摆臂实时数值随 TELEM 约 2 Hz 刷新。

## CANable2

| 步骤 | 说明 |
| --- | --- |
| 1 | CANable2 接到电脑，CANH / CANL / GND 接到关节，总线两端各一个 120 Ω 终端 |
| 2 | 接口选 CAN，“适配器”下拉框出现 `ttyACM*  CANable2`（按 USB 16d0:117e 识别） |
| 3 | 地址填关节 CAN 节点号，点“连接设备” |

连接时上位机依次发送 `C`（关闭）、`V`（读固件版本），收到版本后发送 `S6`、`O` 打开通道；断开时发送 `C`。报文只用经典帧 `t`/`T`（0～8 字节），收到 CAN FD 行直接丢弃。CANable2 为单通道，“通道”选项不显示。

| 阶段 | CANopen 报文 |
| --- | --- |
| 识别 | SDO 读 0x1018:02（须为 0x47320001）、0x1018:03（须 ≥ 0x00030000，否则提示升级固件并断开）、0x1017 心跳周期 |
| 启动 | NMT 启动 `[1, N]`，再经 0x2020 读 INFO、PARAMS、TELEM |
| 遥测 | TPDO1/2/3 实时更新位置、速度、IQ、母线、故障码、MOS 温度；其余字段由 0x2020 TELEM 约 2 Hz 补齐 |
| 运动 | 只走 CiA 402：0x6060 模式，控制字 6 → 7 → 15 使能；RPDO1（位置）/ RPDO2（速度）每 50 ms 刷新 |
| 停止 | 立即发 RPDO2 控制字 0 和 SDO 0x6040 = 0；300 ms 内未确认则 NMT 停止再 NMT 启动 |
| 查询与参数 | 0x2020 分段 SDO：写入一帧 `A5 5A` 请求，再读回应答帧 |
| 掉线 | 超过 3 个心跳周期收不到心跳或 PDO 即断开；SDO 无应答重试 2 次后断开 |

调试时设置环境变量 `JOINT_CAN_DIAGNOSTICS=1`，通信记录会列出每条收发的 slcan 报文。
