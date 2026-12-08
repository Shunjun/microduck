# 飞特 HD1910 与 IMU firmware 1.0/1.1

本页负责飞特硬件后端。两套实机驱动各自提供独立模块入口：

- `duck-control/src/xl330/mod.rs` → `duck_control::xl330::DynamixelIo`，原版 XL330。
- `duck-control/src/feetech1910/mod.rs` → `duck_control::feetech1910::FeetechIo`，飞特 HD1910；同目录 `imu.rs` 对接 IMU firmware 1.0/1.1。

完整文件职责与依赖见[驱动文件关系](hardware-drivers.md)。

通用控制接口保留在 `io.rs`，姿态数据类型保留在公共 `imu.rs`，SFLP 数学解码在公共 `sflp.rs`。主控可为香橙派 Zero 3W；主控系统必须提供可用的串口及其访问权限，
并通过合适的单线半双工 TTL 收发电路连接总线。本驱动不会配置香橙派的引脚复用或设备树。

## 实现范围

`duck-control::feetech1910` 提供串口总线、HD1910 反馈和目标位置写入、IMU 解码及 `RobotIo` 适配器。
实际后端由 robotd TOML 配置决定：

```toml
[bus]
driver = "feetech1910" # 或 "xl330"
```

默认沿用本分叉的 `feetech1910`。同一配置驱动启动校验、普通控制、init、IMU 识别和调试；启动日志记录实际选择。不扫描或猜测协议。更换驱动需要重启 robotd 生效，无需重编译；串口和 P 的变更采用下述控制线程重连流程。
Studio 的「配置 → 硬件」通过 `robot.hardware`/`robot.setHardware` 读取当前与已保存驱动、写入相同配置层；返回 `restart_required`。写入使用 robotd-params 的校验及原子保存，不由网页服务直接修改 `/etc`。两种舵机使用同一网页调试和首次标定流程；XL330 保留固定零位，只开放方向和限位编辑。

串口由 `[bus].port` 或原有的 `--port` 指定，与舵机品牌无关；香橙派配原版 HAT 使用 `/dev/ttyS0`：

```toml
[bus]
port = "/dev/ttyS0"
```

「配置 → 硬件」同时报告已保存的 `configured_port`、控制线程的 `effective_port` 和总线连接状态。`--port` 显式覆盖时，页面禁止编辑端口，后端同样拒绝；默认安装 unit 不携带端口参数。网页保存使用既有分层编辑器：默认 `/etc/robot/robotd.toml` 是基础层，设备用户修改进入 `/var/lib/robot/robotd.toml`，显式自定义路径则直接编辑该文件。端口和 P 更新完成校验及一次原子保存后，通知唯一控制线程停用运动、卸力、释放旧 IO，再打开并验证新连接。保存成功不等于总线已连接；连接失败明确报告，不恢复旧的运动意图。驱动品牌切换通过 `restart_required` 提示重启；此时整组硬件参数（包括端口和 P）都等待重启，不能用旧协议去探测新硬件端口。

正常 P 使用 `policy.gain`，卸力/摔倒 P 使用 `safety.gain_limp`；网页调试保持使用同一个正常 P，不另设会话 P。P=0 也不等于执行扭矩关闭。

设备初始化元数据默认存于 `/etc/robot/feetech1910.json`（沿用路径，两类驱动均可使用）。完成后的 `device-v1` 文件仅保存方向、驱动/型号/固件/模式身份、IMU 和单位，不保存编码器零位或限位。缺少、旧格式、身份不一致或有待恢复事务时进入受限装机，保留网页接口，禁止普通运动。XL330 保留原寄存器检查和替换舵机流程，但不再在启动时覆盖角度限位。最终写入及恢复机制由 [Servo Studio](servo-studio.md) 维护。普通 `--fake`、`--sim` 不需要此文件；显式临时路径可验证模拟初始化。
训练模型及舵机动态配置由配套 `microduck_rl` 仓库维护。主控端协议实现与训练模型能否迁移，是两个独立的验证阶段。

支持：

- 1,000,000 baud、8N1、无流控；复用 rustypot 的 v1 包实现，校验和、回包 ID 与设备错误检查。
- `0x82` 同步读取地址 56、长度 15；舵机保持配置顺序，IMU ID 200 总是排最后。
- 每次读取另查地址 90、长度 96 的 IMU 诊断块，要求诊断版本为 1，陀螺仪与四元数年龄不超过 100 ms。
- HD1910 位置、速度、原始负载、电压、温度、硬件状态、移动标志和原始电流反馈。
- `0x83` 批量写目标位置（42..43）与扭矩开关（40）。写目标前校验所有关节，任何一个目标
  非有限或越界时整批拒绝，不裁剪目标。广播写入没有应答，发送成功不代表舵机已执行。
- 打开时只读校验 IMU 版本/型号，以及每个 HD1910 的型号字节 `[10,31]`、持久配置要求的模式 4 和固件 3.46。
  不自动改 ID、模式、EEPROM、零位、速度或加速度。

尚未实机验证，包括全身 50 Hz 时序、通信恢复、角度方向和负载单位。不得把离线测试通过视为步态验证。

## 固定的协议基线

IMU 参考
[firmware-1.0.0 源码](https://github.com/fanhao375/microduck-replica/tree/c8920e60668eead4b966b57847977e31589589a1/hardware/imu_to_dxl/firmware-1.0.0)，
以 `Core/Inc/protocol.h`、`Core/Src/control_table.c` 与 `Tools/imu_probe.py` 为准。
舵机寄存器参考用户已在实机验证可用的
[飞特调试工具 registers.js](https://github.com/Juxi-Technology/FT-ServoController-web/blob/76e2f5f586a28fc0029432339699e7c9914dca20/js/registers.js)。
这里只实现协议与寄存器访问，没有复制固件或网页代码。

| IMU 地址 | 本版本含义 |
| --- | --- |
| 0..1 | 主版本 1，次版本 0 或 1 |
| 2 | 小端标志 0 |
| 3..4 | 型号 0x4D44，小端 |
| 5 | ID 200 |
| 56..61 | 三轴陀螺仪 i16 小端，17.5 mdps/LSB |
| 62..67 | SFLP 四元数 xyz，fp16 小端，主机重建 w |
| 68 | 采样计数低 8 位 |
| 69 | bit0 未就绪、bit1 通信失败、bit2 自检失败、bit3 读取过慢 |
| 70 | 保留，必须为 0 |
| 71..76 | 原始加速度（此驱动不消费） |
| 81..84 | 完整采样计数（此驱动使用快读块的低 8 位） |
| 85 | RAM 标记（此驱动不写） |
| 90..185 | 24 个 u32 小端诊断字；174..177 为诊断布局版本 1 |

固件 1.1 使用实机身份、姿态和诊断抓包验证。只接受明确的 1.0/1.1，仍要求小端、型号 0x4D44、ID 200、诊断 revision=1、100ms 时效及有效状态位/四元数。未知版本不放行。自动姿态标定见 [Servo Studio](servo-studio.md#标定)。

不采用旧版地址 124 的 IMU 数据布局，也不采用 Dynamixel 2.0 的 CRC/fast sync read。

只统计计数变化的有效样本；连续收到相同计数不会推进 25 个样本的预热。计数 255→0 正常处理。
IMU 状态故障、非法四元数、无效或过期诊断、恢复次数变化会清除就绪状态并重新预热。通信超时/短包仍拒绝当帧，但不会清空最近有效姿态的收敛状态；就绪仍受 100 ms 样本时效限制，过期后必须重新预热。
没有新样本超过 100 ms 时拒绝该帧。bit3 表示读取过慢，不单独使姿态失效。
全零四元数字节是固件的未就绪标记；负零编码的单位姿态可正常解码。

## 先运行只读检测

在仓库 `microduck` 目录内，使用实际的串口设备路径和舵机 ID：

```sh
cargo run -p duck-control --release --example feetech_probe -- /dev/ttyUSB0 1,2 1,0,0,0
```

最后一项为传感器坐标到机身坐标的单位四元数 `[w,x,y,z]`；`1,0,0,0` 只表示坐标轴一致，
必须按安装方向修改。只接 IMU 时把 `1,2` 改为 `-`。此命令只读取约 5 秒，不开扭矩、不写位置。
它要求指定的每个设备都响应，失败即报错退出，不扫描 ID、不自动修复配置。
串口不能同时被网页调试工具或其他程序占用。

确认 `ready=true`、姿态方向正确、温度/电压合理，并记录所有舵机的原始位置，再开始机械标定。

## 接入控制接口前的标定

robotd 正常入口使用 `FeetechIo::from_registers(bus, Config)`：配置由新鲜硬件快照和主控元数据组合而成，构造器再次只读核对，不应用主控保存的偏移。通用库的 `new/open` 保留显式 RAM 配置用途，正式启动不调用这条旧路径。

- 寄存器快照提供 15 个实际 ID、偏移、最小/最大角、型号、固件、模式和锁状态。
- 主控文件提供各关节方向（±1）、IMU 安装四元数、速度及电流单位。
- 运行时关节零坐标固定 2048，实际目标限位来自寄存器且必须在 0..4095 内。
- 旧格式软件零位或方向缺失不能冒充已完成初始化，需要重新确认。

位置寄存器使用 16 位符号幅值编码：bit15 表示负方向，低 15 位为幅值，解码范围为
−32767..32767；负零解码为 0。目标位置按同一格式编码，不能直接使用二进制补码。
原始反馈保留有符号、多圈读数，不把反馈直接截断或取模伪造为有效目标。
实机固件 3.46、模式 4 下，目标 10240 在使能力矩后反馈为 4095，目标 −6144 反馈为 0。
因此网页调试的 Position/FollowPosition 目标必须在 0..4095；寄存器能编码某个值不代表位置模式会执行该值。
应用中位偏移时先验证全部扭矩关闭、输出上限为零；若反馈仍超出单圈，发送 0x0A 清除易失圈数，
再验证偏移未变、输出仍为零、反馈回到 0..4095，才用新反馈建立目标。失败保持零输出，不恢复上限。
0x0A 不是 0x06 恢复出厂，不写 EEPROM；重复应用相同坐标不会累加偏移。
机械限位来自舵机寄存器并由舵机执行。正常策略驱动只转换并批量下发目标，不按机械限位拒绝整组目标；保留有限数值及位置寄存器可编码范围校验。旧有符号坐标配置仅供诊断/重新标定，不用于正常启动。
调试位置字段改为有符号整数，本轮部署须同时更新 robotd、Studio 等 IPC 客户端至 API 86。

位置换算为 `direction × (ticks − zero_ticks) × 2π/4096`。速度按符号幅值（bit15 为方向）解码，
再乘该关节方向及显式配置的速度单位。电流以原始无符号读数乘显式配置的电流单位；若实机
电流格式与调试页面的无符号读数不同，必须先核实并更新解码。不会把未知电流/速度单位冒充物理单位。

`RobotIo::slow_sensors` 返回最近一次成功快读中的电压和温度，调用前必须有一次成功读数。
`RobotIo::set_gain(kp)` 直接把 P 写入 HD1910，范围为 0..254，不做 XL330 数值换算。
随仓库提供的配置与内建飞特默认值均为 `[policy] gain=6`、`[safety] gain_limp=2`。
两个全局值保存在主控配置里。飞特正常控制使用正常 P，摔倒卸力使用卸力 P；
不再按站立、动作或恢复姿态另算 P。XL330 省略 P 时仍采用原来的 200、50 默认值。
标定 JSON 不接受 `gain_scale`，也不保存调试专用或逐舵机 P。
运行时写入和回读 SRAM Kp（地址 50），保留 D/I；地址 21 是上电预设，启动时赋给地址 50。
模式切换不改 EEPROM 或地址 55 的锁。依据为[官方 HLS 内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/)。
默认 6、2 是本项目配置，不是厂家出厂值，也不表示与 XL330 数值等效。
实际固件上的即时响应、模式 0/4 的增益单位仍需台架验证，读回成功不等于动力学已校准。

`reboot` 尚未实现，明确报不支持，不误发其他协议的命令。真实动作验证前仍需完成：

1. 标定零位、方向、限位、安装方向、速度/电流单位和增益比例。
2. 通过 HAT 测量混合总线最坏时延，确认临时 P 在实际固件上生效。
3. 对齐训练模型的观测、动作、机械质量和舵机动态，必要时重新训练。

## 离线验证

```sh
cargo test -p duck-control
cargo clippy -p duck-control --all-targets -- -D warnings
```

测试覆盖混合总线排序、版本拒绝、短通信错误保留有时效的就绪状态、真实 IMU 故障重新预热、采样计数回绕、重复采样预热、冻结超时、
实际串口包的校验和/回包 ID/设备错误、非法 fp16、诊断版本、符号幅值/关节单位转换、整批拒绝非法目标和写入地址。
不连接真实串口，不代表已通过 Orange Pi/HD1910 的电气或运动测试。


## 头部 IMU 与香橙派排针（2026-11-23 只读检查）

头部 IMU 与本后端的身体 IMU ID200 是两条链路。原 HAT 的头部 I²C 使用物理 3（SDA）/5（SCL）；香橙派 Zero 3W A733 对应 PB3/TWI0-SDA、PB2/TWI0-SCK，需要 I²C0，而非原 Radxa 上的 Linux I²C3。来源为 Pollen HAT main/sensors 原理图和用户提供的 A733 手册（印刷 98 页，PDF 105 页）。

在 192.168.11.170 实机只读检查时，这两个引脚均为 OFF，没有 /dev/i2c-0，orangepiEnv.txt 没有 overlays 项；系统具备 /boot/dtb-6.6.98-sun60iw2/allwinner/overlay/sun60i-a733-i2c0.dtbo。未修改启动配置、未重启、未读取到该总线上的芯片 ID。现有其他 I²C 节点属于别的控制器，不可据此认为排针总线已启用。

HAT 有不同硬件修订，头部芯片不能只凭“原版 HAT”认定为 BMI088；开启对应总线后，应只读芯片身份确定使用 BMI088 或相应 LSM 系列驱动。当前 tofd 的 Zero3 路径预期 BMI088，头部数据流默认关闭。通过显式 bus 配置选择正确总线，不应为改一个总线而冒用另一整机板型。


### Selected-joint fine adjustment

Studio separates live position previews from settings awaiting Save. A candidate offset previews at `baseline goal + candidate offset - baseline hardware offset`; the baseline is the commanded goal, never an accumulated feedback sample. Ordinary target previews retain the candidate offset correction. The preview stays in the old hardware coordinate frame. Saving a changed offset verifies its expected old register value, stages the offset in RAM and translates the controller's held goal once by `old offset - new offset`. It preserves other joints' settings and commissioning progress. During commissioning EEPROM remains untouched until Finish; initialized maintenance uses a selected-servo identity-verified commit that restores its prior hold/off state. Output ceilings are edited as drafts and applied on Save through the existing recovery-journal ceiling path. API 95 adds `joint_adjustment`; upgrade robotd, Studio and robotctl together.

Position previews are available in active servo debug sessions on initialized robots as well as during first-time commissioning. Preview ranges need not include the standard reference; only saving calibration requires a reference-compatible interval. Exact preview goals are sent immediately, including one-tick edits inside the arrival tolerance. A preview may retarget its own joint, while ordinary explicit motions keep exclusive ownership.


Single-servo operations validate only their own feedback. Pending previews are tracked by servo ID; a failure does not discard another servo's queued request. Editing a partial limit input does not block zero-offset previews or Reset. Unloaded zero-offset edits never enable torque; their candidates may be saved without requiring measured arrival. Maintenance saves persist only the selected servo, preserve other servos' goals/output states, and advance that servo's rollback boundary so Exit does not undo a successful save. Output-ceiling-only saves do not write zero/limit EEPROM. The existing sustained hardware-fault and load protection still applies independently of metadata validation.
