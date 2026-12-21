# FOC 关节固件通信协议

本文只写固件**实际实现**的内容，与上位机 `host/qt`（JointConsole）一致。
固件版本 `FWVER=196608`（0x00030000，3.0）。

## 1. 通信口

| 通信口 | 物理层 | 格式 | 地址 |
|---|---|---|---|
| H1 调试串口 | USART1，115200 8N1 | 一行文本一个命令，`\n` 或 `\r` 结尾 | 无 |
| RS485 | USART2，115200 8N1，半双工 | 帧（第 2 节），帧内是同样的文本命令 | 节点 `NODE=1` |
| CAN | FDCAN1，经典 CAN 2.0A，500 kbit/s | CANopen / CiA 402（第 9 节） | 节点 `CANID=1`（`CANID n` 可临时改，不保存） |

三个口共用同一套文本命令。每轮主循环每个口最多处理一条命令，谁也挤不掉谁；`STOP` 在同一轮内生效。

## 2. RS485 帧

| 字节 | 内容 |
|---|---|
| 0–1 | `A5 5A` |
| 2 | 节点号（1–247） |
| 3 | 类型：1 = 请求，2 = 应答 |
| 4–5 | 序号，小端；应答原样返回 |
| 6–7 | 载荷长度，小端；请求 1–63，应答 ≤ 4096 |
| 8… | 载荷：请求为一条文本命令（仅可见 ASCII），应答为文本行 |
| 末 2 字节 | CRC16-Modbus（多项式 0xA001，初值 0xFFFF），算从节点号到载荷末尾，小端 |

- 节点号不对、CRC 错、含控制字符、长度为 0 或超过 63 的请求一律丢弃，不回复。
- 字节间隔超过 100 ms，半帧作废。
- 收到请求后至少隔 2 ms 才回复；回复期间 PB5 拉低打开发送。
- 应答超过 4096 字节时，载荷换成 `ERR RESPONSE OVERFLOW`。

## 3. 文本命令

- 命令字不区分大小写，参数之间可有多个空格，整行最长 63 个字符。
- 成功回复以 `OK <命令字>` 开头；失败回复以 `ERR ` 开头。每行以 `\r\n` 结束。
- 例外：`MOVE`、`HOLD` 回复 `OK POSITION ...`；`RESET` 回复 `OK RESETTING`；查询命令回复 `INFO ...` / `TELEM ...` / `PARAMS ...` / `CPUFAULT ...` / `HELP ...`。
- “停机”指：状态 `ST=WAIT`、没有排队的启动、PWM 关闭。

### 3.1 运动命令

运动命令（`SPEED`、`POSITION`、`MOVE`、`HOLD`、`START`）都需要先 `MOTOR n` 确认型号。

| 命令 | 参数 | 成功回复 | 说明 |
|---|---|---|---|
| `MOTOR n` | 1–4 | `OK MOTOR TYPE=n` | 确认型号。仅停机、无故障时可用。复位后必须重新发 |
| `SPEED rpm` | 0 或 ±10…RMAX（电机侧） | 运行中：`OK SPEED RPM=x`；停机：`OK SPEED START QUEUED RPM=x`；为 0 且停机：`OK SPEED PRESET RPM=0; PWM OFF` | 停机时会先自动校准（第 7 节），再进入速度环 |
| `IFSPEED rpm` | 0 或 ±10…RMAX（电机侧） | `OK IFSPEED RPM=x`；停机时发 0：`OK IFSPEED PRESET RPM=0; PWM OFF` | 不用编码器的速度（I/F）：电流环让一个大小为 ICC 的电流矢量按目标速度旋转，转子跟着转。不需要编码器、校准或保存的位置。启动先在 0° 通电让转子对齐（电流按 10 A/s 升起，至少 0.6 s，且等电流升满才开始转，带重载起步也是满电流；40 A 要 4 s），再以 200 rpm/s 加速；运行中可改速度（0 = 停转并用电流保持）。负载超过该电流的力矩会失步；有编码器时，编码器转速持续低于目标一半约 1 s 报堵转。PLIM=1 且编码器有效时，超出位置范围照样报限位故障（和 SPEED 一样）。只能从停机（WAIT、PWM 关）开始；运行中其他运动命令回 `ERR IFSPEED RUNNING; STOP FIRST` |
| `POSITION n` | ±1000000000 counts（电机侧累计） | `OK POSITION COUNTS=n` | 停机时先校准再进入位置环。加减速最多为输出轴 200°/s²（6:1 为电机 200 rpm/s），且不超过电机 1000 rpm/s（36:1 约 167°/s²）；起步的加速度在 0.3 s 内慢慢加上 |
| `MOVE n` | 相对当前位置的 counts | `OK POSITION COUNTS=目标` | |
| `HOLD` | 无 | `OK POSITION COUNTS=当前位置` | 在当前位置保持 |
| `START [rpm]` | 可选 rpm | `OK START QUEUED RPM=x` 或 `OK START PRESET RPM=0; PWM OFF` | 调试用 |
| `STOP` | 无 | `OK STOP PWM OFF`（有故障时 `OK STOP PWM OFF; FAULT LATCHED`） | 任何口、任何状态都立即关 PWM，CAN 驱动回到 Switch On Disabled |
| `RESET` | 无 | `OK RESETTING`，随后芯片复位；故障只有通信（`FLT=1024`）且 PWM 已关、摆臂没在刹车时，不复位，回 `OK RESETTING SOFT`，型号和校准保留 | 只在故障锁定（`ST=FAULT`）且 PB10 未报警时可用 |

运动命令常见失败回复：

| 回复 | 原因 |
|---|---|
| `ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4` | 复位后还没确认型号 |
| `ERR SPEED EXCEEDS MOTOR RMAX` | 转速超过当前 RMAX |
| `ERR NOT READY; CHECK TELEM READY/ENC/FLT` | `READY=0`（ADC 自检、编码器、电源、位置等未就绪） |
| `ERR FAULT RESET REQUIRED` | 故障已锁定 |
| `ERR SPEED REQUIRES WAIT OR RUN` / `ERR POSITION REQUIRES WAIT OR RUN` | 正在校准 |
| `ERR POSITION LIMIT` | 目标超出软限位或 ±1e9 |
| `ERR POSITION OUT OF RANGE; STOP AND ZEROPOS` | 当前位置超出 ±1e9，无法做相对移动 |
| `ERR SPEED MODE FAILED` / `ERR POSITION MODE FAILED` | 运行中切换模式失败 |
| `ERR CAN OWNS CONTROL` | CAN 驱动处于 Ready to Switch On 及以上，H1 / RS485 的运动命令不执行 |
| `ERR USE CIA402` | 经 CAN 0x2020 发出的运动命令；CAN 上的运动只走 CiA 402 |

### 3.2 参数命令（只在停机时有效，不会让电机转）

| 命令 | 参数与范围 | 成功回复 | 失败回复 |
|---|---|---|---|
| `PERF 0/1` | 1 = 打开型号最高转速与电压 | `OK PERF=n` | `ERR PERF REQUIRES CONFIRMED WAIT PWM OFF` |
| `TUNE skp ski ppk swin` | SKP 500–5000，SKI 0–10000，PPK 4–55，SWIN 10/20/40；`TUNE RESET` 恢复默认 | `OK TUNE` | `ERR TUNE REQUIRES CONFIRMED WAIT PWM OFF AND VALID RANGE` |
| `CURRENT icc icp ipt irt irate ifrate` | 200 ≤ ICC ≤ ICP ≤ 电机上限 IMAX（100 系列 40000、86 系列 21000 mA），IPT 0–1000 ms，IRT 500–10000 ms，IRATE/IFRATE 100–20000 mA/s 且为 100 的倍数；`CURRENT RESET` 恢复该型号默认：ICC = ICP = IMAX，IPT 0，IRT 2000，IRATE/IFRATE 5000。这组设置管所有模式（SPEED、POSITION、IFSPEED、摆臂） | `OK CURRENT` | `ERR CURRENT REQUIRES STOPPED AND VALID RANGE` |
| `PVEL rpm` | 1–RMAX，位置环最高转速 | `OK PVEL` | `ERR PVEL REQUIRES WAIT AND 1..RMAX` |
| `VLIM n` | 20–1000‰（PERF=1：UE9017 至 1350，UE6815 至 1154） | `OK VLIM=n` | `ERR VLIM REQUIRES WAIT PWM OFF AND MODEL RANGE` |
| `STARTMOD n` | 40–200‰ | `OK STARTMOD=n` | `ERR STARTMOD REQUIRES WAIT PWM OFF` |
| `LIMIT min max` / `LIMIT OFF` | min < max，当前位置必须在范围内 | `OK LIMIT` | `ERR LIMIT REQUIRES WAIT AND CURRENT POSITION IN RANGE` |
| `HOLDCFG k d i` / `HOLDCFG RESET` | k 1–50000 mA/°，d 1–50 mA/rpm，i 200–50000 mA（实际受 ICC/ICP 限制；默认 = IMAX，即只受 ICC/ICP 限制） | `OK HOLDCFG` | `ERR HOLDCFG REQUIRES STOPPED AND VALID RANGE` |
| `ZEROPOS` | 当前位置设为 0（不存 Flash；须先 `MOTOR n`，软限位须关闭） | `OK ZEROPOS` | `ERR ZEROPOS REQUIRES MOTOR SELECTION; USE MOTOR 1..4`（型号未确认，位置不变）/ `ERR ZEROPOS REQUIRES STOPPED LIMIT OFF` |
| `PARAMSAVE` | 保存当前参数到 Flash | `OK PARAMSAVE` | `ERR PARAMETERS STATE/STORAGE/BINDING/RANGE; SAVED LIMITS MUST INCLUDE ZERO` |
| `PARAMLOAD` | 从 Flash 载入（型号需一致） | `OK PARAMLOAD` | 同上 |
| `PARAMDEFAULT` | 恢复默认（只改内存） | `OK PARAMDEFAULT` | 同上 |
| `PROFILESAVE` | 保存参数并标记“上电复用本机校准” | `OK PROFILESAVE` | `ERR PROFILE REQUIRES STOPPED VALID CONFIGURATION` |
| `CALSAVE` | 保存本次校准得到的电角度零点 | `OK CALSAVE` | `ERR CALIBRATION STORAGE/STATE/BINDING; KEEP PWM OFF` |
| `CALLOAD` | 载入已保存的零点（下次启动跳过校准） | `OK CALLOAD` | 同上 |
| `CALCLEAR` | 清除已保存的零点 | `OK CALCLEAR` | 同上 |
| `CANID n` | 1–127，只改内存并重启 CAN | `OK CANID` | `ERR CAN CONFIG REQUIRES STOP` / `ERR CAN INIT` |
| `CANRESET` | 重启 CAN | `OK CANRESET` | 同上 |

型号保存规则：`PROFILE=1` 时，复位后 `MTYPE` 仍显示保存的型号，但 `MCONF=0`；发 `MOTOR n`（同型号）后自动套用保存的参数和校准。关节控制台连上这样的设备（`PROFILE=1` 且 `NVMOTOR`=`MTYPE`）后会自动发这条 `MOTOR n`，复位后再发一次；没固化型号的设备要用户自己选型号。

### 3.3 查询命令（任何时候都可用，只读）

| 命令 | 回复 |
|---|---|
| `INFO` | `INFO ...`（第 4 节） |
| `TELEM` | `TELEM ...`（第 5 节） |
| `PARAMS` | `PARAMS ...`（第 6 节） |
| `CPUFAULT` | `CPUFAULT API=1 VALID= PENDING= FWVER= PC= LR= CFSR= HFSR= W0=… W95=` |
| `PING` | `OK PING` |
| `HELP` | `HELP ...` 一行命令清单 |

未知或格式错误的命令回复 `ERR COMMAND; SEND HELP`。

### 3.4 主动输出（只在 H1 上出现）

下列行不是对请求的回复，上位机会忽略它们：

| 行首 | 何时 |
|---|---|
| `EVT BOOT FOC JOINT FWVER=...` | 上电 |
| `EVT ADC ...` | ADC 自检状态变化 |
| `EVT ALIGN ...` / `EVT DIRECTION ...` / `EVT CALIBRATION PASS ...` / `EVT FAST START ...` | 校准过程 |
| `EVT FAULT LATCHED FLT=n; PWM OFF; RESET REQUIRED` | 故障锁定 |
| `ERR ALIGNMENT NOT STABLE` | 对齐时转子不稳（唯一的主动 ERR 行，上位机专门识别） |
| `CPUFAULT ...` | 上电时发现上次 CPU 异常记录 |

经 CAN 0x2020 发出的命令，回复只从 0x2020 读回，不在 H1 输出。

## 4. INFO 字段

| 字段 | 值 |
|---|---|
| `API` | 1 |
| `FWVER` | 196608 |
| `RS485API` / `CANAPI` | 1 |
| `NODE` | RS485 节点号 |
| `CANID` | CAN 节点号 |
| `UID` | 芯片 96 位唯一编号，24 位十六进制 |
| `CSHUNTuOhm` | 500（采样电阻 µΩ） |
| `CSENSEuVA` | 25000（电流采样 µV/A） |
| `WIRING` | `VWU`（电机线序） |
| `BOARD` | `CP2624V02` |
| `ENCRES` | 16384 |
| `HW` | `STM32G473` |
| `CAPS` | `TELEM,PARAMS,SPEED,POSITION,CURRENTCFG,TUNE,CALSTORE,PARAMSTORE,PROFILE,POSSTORE,HOLDCFG,CPUFAULT,CANOPEN` |

## 5. TELEM 字段

位置、转速都是电机侧；输出轴角度 = counts × 360 / (16384 × GEAR)。

| 字段 | 含义 | 单位 / 取值 |
|---|---|---|
| `API` | 1 | |
| `MS` | 上电毫秒数 | ms |
| `ST` | 启动状态（第 7 节） | `WAIT ALIGN ZERO DARM DPROBE DSET RUN FAULT` |
| `START` | 有排队的启动 | 0/1 |
| `AST` | ADC 自检 | `VREF` `ZERO` `PASS` |
| `MODE` | 控制模式 | `OFF SPEED POSITION DIRPROBE OPEN CURRENT ARM IFSPEED`（ARM 见 ARM.md；IFSPEED 时 TGTm 是电流矢量的转速） |
| `EN` | 使能请求 | 0/1 |
| `MOE` | PWM 主输出 | 0/1 |
| `FLT` | 故障位（第 8 节） | 位图 |
| `ANG` | 编码器原始角度 | 0–16383 |
| `ENC` | 编码器有效 | 0/1 |
| `SPDm` | 转速 | 0.001 rpm |
| `SPDV` | 转速有效 | 0/1 |
| `POS` | 累计位置 | counts |
| `POSAPI` | 1 | |
| `POSVALID` | 位置可用（每次上电从 0 开始，确认型号后为 1） | 0/1 |
| `PFAIL` | 供电跌落锁定（需复位） | 0/1 |
| `PTGT` | 位置目标 | counts |
| `IQ` / `IQref` / `ID` | q 轴电流 / q 轴指令 / d 轴电流 | mA |
| `PCMDm` | 位置环输出的转速指令 | 0.001 rpm |
| `TGTm` | 斜坡后的转速目标 | 0.001 rpm |
| `IQLIM` | 当前电流上限 | mA |
| `VSAT` | 电压饱和 | 0/1 |
| `VMOD` | 电压矢量幅值 | ‰ |
| `VLIM` | 电压上限 | ‰ |
| `PHOLD` | 位置保持中 | 0/1 |
| `BUSmV` | 母线电压 | mV |
| `MOSmC` / `MOSOK` | MOS 温度 / 传感器有效 | 0.001 °C / 0/1 |
| `MOTmC` / `MOTOK` | 电机温度 / 传感器有效 | 0.001 °C / 0/1 |
| `MTYPE` | 型号 | 1–4 |
| `MCONF` | 型号已确认 | 0/1 |
| `GEAR` | 减速比 | 6/36 |
| `RMAX` | 当前最高转速 | rpm |
| `CANOWN` | CAN 驱动处于 Ready to Switch On 及以上 | 0/1 |
| `PLIM` | 软限位开启 | 0/1 |
| `CAL` | 电角度已校准 | 0/1 |
| `PVEL` | 位置环最高转速 | rpm |
| `INPOS` | 到位 | 0/1 |
| `PWR` | 电源 / 温度状态位 | 位图，见第 8 节 |
| `READY` | 可以启动 | 0/1 |
| `HAGE` | 距上次有效主机命令 | ms |
| `CANTEC` / `CANREC` | CAN 发送 / 接收错误计数（FDCAN ECR，≥128 为被动错误） | |
| `CANBO` | CAN 总线关闭次数（上电以来） | |
| `CANLOST` | CAN 接收丢失的帧数（上电以来） | |
| `RSERR` | RS485 错误计数 | |

## 6. PARAMS 字段

| 字段 | 含义 |
|---|---|
| `API` `TAPI` `CAPI` `NVAPI` `HAPI` | 均为 1 |
| `HSTIFF` `HDAMP` `HCUR` | 位置保持刚度 mA/°、阻尼 mA/rpm、电流 mA |
| `SKP` `SKI` `PPK` `SWIN` | 速度环 P（0.001 mA/rpm）、速度环 I（0.001 mA/(rpm·s)）、位置环 P、测速窗口 ms |
| `IMAX` | 电机电流上限 mA（相电流峰值）：手册瞬时最大电流，UE9017 36 Arms 受板子限到 40000（硬件比较器约 50 A），UE6815 15 Arms = 21000。所有模式（ICC/ICP、IFSPEED、摆臂）都不超过它，ICC/ICP 默认就是它；软件过流跳闸比它高 5 A。超过额定（UE9017 12 Arms ≈ 17 A，UE6815 5 Arms ≈ 7 A）电机会发热，只能短时间运行；固件不保护电机温度 |
| `ICC` `ICP` `IPT` `IRT` `IRATE` `IFRATE` | 持续电流、峰值电流 mA，峰值时间、恢复时间 ms，电流上升 / 下降速率 mA/s。所有模式的电流上限（摆臂：IPT > 0 时 ICP，否则 ICC，峰值时间用完后 ICC；IFSPEED 的电流就是 ICC）。选型号后默认 ICC = ICP = IMAX；这次改动以前保存的参数，载入时电流按这个默认（再保存一次就按保存的值） |
| `IUSED` | 已用峰值时间 ms |
| `NVCAL` | 已存校准：0 无，1 与本机匹配，2 不匹配，3 不支持 |
| `NVE0` | 已存零点 |
| `MTYPE` `MCONF` `GEAR` `POLES` | 型号、已确认、减速比、极对数 |
| `EDIR` | 编码器方向，-1 |
| `E0` | 当前电角度零点 |
| `Uoff` `Voff` | 电流采样零点（ADC 码） |
| `PERF` `RMAX` `PVEL` `VLIM` `SMOD` | 高性能开关、最高转速、位置环转速、电压上限 ‰、启动调制 ‰ |
| `PLIM` `PMIN` `PMAX` | 软限位开关与范围（counts） |
| `CANID` `NODE` `BAUD` | CAN 节点、RS485 节点、串口波特率 115200 |
| `CAL` | 电角度已校准 |
| `ENCTYPE` `ENC2` `CANBAUD` | `MT6816`、0、500000 |
| `BUSUV` `BUSOV` | 母线欠压 8000 mV、过压 55000 mV |
| `MOSTMAX` `MOSPROT` `MOSDELAY` | MOS 过温 105000 m°C、保护开启、持续 100 ms 停机 |
| `MOTTMAX` `MOTPROT` | 电机温度提示线 125000 m°C、不保护（0） |
| `BUSPROT` `BUSIPROT` | 母线电压保护 1、无母线电流保护 0 |
| `CFGAPI` | 1 |
| `NVPARAM` | 已存参数：0 无，1 与当前型号匹配，2 不匹配，3 不支持 |
| `NVSEQ` `NVMOTOR` | 已存参数序号、型号 |
| `CFGDIRTY` | 内存参数与已存参数不同 |
| `PROFILEAPI` `PROFILE` | 1、型号是否已固化 |
| `ENCRES` | 16384 |

## 7. 启动状态（`ST`）

停机时收到运动命令后：

| ST | 做什么 | 时间 |
|---|---|---|
| `WAIT` | 停机；有排队启动时先确认转子静止 80 ms（移动 ≤ 4 counts） | |
| `ALIGN` | d 轴 1 A 把转子拉到电角度 0 | 250 ms |
| `ZERO` | 转子稳定 80 ms 后记录零点；1.5 s 内不稳则报 `ERR ALIGNMENT NOT STABLE` | ≤ 1.5 s |
| `DARM` | 零电流，等转子静止 60 ms | ≤ 2 s |
| `DPROBE` | q 轴 300 mA（180 ms 后升到 500 mA）试转，正向 ≥ 12 counts 判定方向对；反向则零点翻转 180° 再试一次 | ≤ 500 ms |
| `DSET` | 再次等静止，然后进入速度环或位置环 | ≤ 2 s |
| `RUN` | 闭环运行 | |
| `FAULT` | 故障锁定，PWM 关闭，只能 `RESET` | |

本次上电已校准过（或 `CALLOAD` / 型号固化恢复了零点）时，从 `WAIT` 直接进入 `RUN`。

## 8. 故障位（`FLT`）与电源状态位（`PWR`）

| FLT 位 | 含义 |
|---|---|
| 0 | 硬件过流（PB10 刹车输入） |
| 1 | 编码器 |
| 2 | 软件过流（UE9017 30 A，UE6815 20 A） |
| 3 | 校准失败 / 自检失败 |
| 4 | 堵转（目标 > 20 rpm、实际 < 3 rpm、电流 ≥ 600 mA 持续 2 s） |
| 5 | 超速（RMAX + 150 rpm 持续 100 ms） |
| 6 | ADC |
| 7 | 保留（本固件不会置位） |
| 8 | 电源（母线 8–55 V、12 V 10–16 V 之外） |
| 9 | MOS 过温（≥ 105 °C 持续 100 ms） |
| 10 | 通信超时（串口 1.5 s 无命令；CAN 在 Operation Enabled 期间超过 0x2003 设定时间没有控制字） |
| 11 | 超出软限位 |
| 12 | 上次复位前发生 CPU 异常（上位机显示为未知位） |

| PWR 位 | 含义 |
|---|---|
| 0 | 电源监测未就绪 |
| 1 / 2 | 母线欠压 / 过压 |
| 3 / 4 | 12 V 欠压 / 过压 |
| 5 / 6 | MOS 温度传感器异常 / 过温 |
| 7 / 8 | 电机温度传感器异常 / 过温（只提示） |
| 9 | 监测超时 |

## 9. CAN

CAN 只用经典 CAN 2.0A、500 kbit/s 的标准 CANopen / CiA 402 帧，全部内容见 [CANOPEN.md](CANOPEN.md)。
