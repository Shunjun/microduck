# Servo Studio

`studio` 是独立 Rust/Axum 网页包。默认发布包使用 Studio 替代 mediad 网页服务，新增调试功能的设备操作统一由 robotd 负责。mediad 程序与可选服务文件保留。使用步骤、默认端口和启动命令唯一维护于 [studio/README.md](../../studio/README.md)。

## 文件边界

- `studio/src/lib.rs`：嵌入网页资源、JSON 路由、请求大小与同源检查；`rpc.rs`：有超时和大小上限的本机 JSON-RPC 客户端。
- `studio/frontend`：React/TypeScript 网页，五页面路由、配置与首次标定引导。使用实际 shadcn/ui 组件和 Tailwind；全局 CSS 仅维护共享主题及基础样式。WebGL 与媒体引擎负责网格姿态绘制及 WebRTC 信令，页面由 React 管理生命周期。
- `studio/web-dist`：前端构建产物，由 Rust 嵌入；发布/开发打包先构建前端，设备无 Node 依赖。旧 DOM 页面不再提供 HTTP 路由。
- `robotd/src/servo_debug.rs`：有界命令队列、执行回执、保持/指定位置、零位预览、EEPROM 提交和恢复日志。所有串口操作均在原控制线程执行。
- `duck-control/src/servo_debug.rs`：受限操作与反馈结构、零位计算、静态 IMU 水平校正和显式模拟设备。
- `duck-control/src/feetech1910/debug.rs`：复用现有 FT 传输，逐颗报告舵机异常；调试读数不依赖 IMU。调试启动后端拒绝普通运动接口。

## IPC 和控制状态

协议版本 69 新增 `robot.servoDebug`，参数为含 `op` 的对象。操作：`status`、`enter`、`exit`、`scan`、`mode`（off/hold）、`position`（id/ticks）、`torque`（id/on，网页提供卸力）、`settings`（原顺序 15 个关节）、`home`、`capture`、`save`、`units`（显式速度/电流单位）、`finish`（校验并结束装机）、`set_zero`（id/ticks，单关节硬件中位偏移持久化）、`imu_capture`（可选已确认安装 mount）、`imu_save`。参数在 robotd 用严格类型验证。

status 即时读取最近快照，其余命令进入容量 8 的队列。控制线程执行后才回应；过期或调用方已取消的命令不执行。请求等待 46 秒，内部队列期限 45 秒，Studio RPC 上限为 50 秒。目标移动在容差内或两秒后切回保持状态；两秒只改变状态，不中止舵机运动或重写目标。

进入后普通策略及意图不能控制舵机。固定保持建立当前位置目标后再改变 P 和使能。退出明确卸力，正常策略须重新启用；正在关机收姿时不允许进入。一次断连或卸力失败不应继续追踪旧目标；卸力对仍可响应的设备尽力执行，并逐项报告无法确认的设备。

缺少或无效飞特标定时，普通 robotd 自动进入装机状态，保持原实例锁和唯一串口所有权，不创建正常运动输出。移除额外的 `--servo-debug` 开关。标定未完成、总线等待连接或正在重连时，配置和最近状态仍可查询；不可执行的调试请求明确报错，不让用户只能等待队列超时。网页初次连接检测 `calibration_required` 后进入引导：选择硬件/串口、只读检查、明确开始并保存标准姿态、确认方向与机械限位、独立身体 IMU 标定、核对必要单位、明确完成。进度以设备当前数据为准。

API 85 起，两类舵机共用初始化状态、调试请求和持久事务。API 87 起，中间采样、方向、限位、IMU、单位每步原子保存到同目录 `*.commissioning.json`。刷新和进程重启均恢复已保存进度。最终 `finish` 卸力后写入舵机并逐项回读，成功后原子保存主控元数据，清理恢复日志并重开正常 IO；完成不自动使能。端口/驱动配置独立于关节标定草稿。尚未建立舵机事务时，独立 IMU/单位保存沿用未初始化的元数据文件；建立事务后，步骤保存写入检查点，两者均不视为完成初始化。

第一次临时坐标变更前，`servo_debug/transaction.rs` 将实际寄存器快照及原主控文件写入同目录 `*.servo-transaction.json`，fsync 文件和目录。开始 EEPROM 写入前先持久标记 `hardware_started`。硬件与正式配置均提交后，日志先记录完成目标及配置内容，再清理检查点和日志；收尾中断时核对已提交内容并完成清理，不重复写 EEPROM 或回滚成功提交。任何未清理日志均阻止正常启动；半批写入或主控提交失败后，禁止新的运动，退出/重新进入调试会在卸力状态恢复原寄存器及原文件。恢复失败保留日志，不冒充完成。不要手工删除恢复日志来绕过保护。

最终主控文件使用 `servo_calibration_storage="device-v1"`、`initialized=true`，仅保存安装方向、驱动和舵机型号/固件/模式身份、IMU、单位及附加元数据；不保存零位偏移和最小/最大编码器值。正常启动从实际寄存器建立运行参数，主控仍执行有限值和硬件范围检查，内部限位由舵机执行。旧格式文件须重新通过向导确认，不在启动时自动把旧主控数值覆盖到 EEPROM。

### 命令行调试入口

`robotctl debug` 与 `robotctl robot debug` 使用同一组命令，直接调用 `robot.servoDebug`，不经 Studio、不打开串口：

```sh
sudo robotctl debug status --json
sudo robotctl debug enter --yes
sudo robotctl debug scan --json
sudo robotctl debug mode hold --yes
sudo robotctl debug mode off --yes
sudo robotctl debug exit --yes
```

`off` 只卸力，调试会话仍在；`exit` 才真正退出并恢复原硬件参数，保留已保存的检查点，解除更新预检的调试会话阻止。修改命令必须显式传 `--yes`，CLI 不弹交互提示。`mode` 使用主控配置中的全局正常/卸力 P，不接受单独 P 参数。`prepare` 开始新一轮临时中位、`capture` 采集标准姿态、`finish` 完成并落盘。高级操作通过 JSON 对象转发，例如 `sudo robotctl debug request '{"op":"position","id":31,"ticks":2100}' --yes`；参数和可执行状态始终由 robotd 校验。

网页顶部“调试模式”开关读写真实会话开关，关闭时下方调试/标定功能禁用；关闭临时标定恢复原硬件参数并保留检查点。API 84 的 `calibration_temporary` 标记会话内草稿，页面刷新据此及参考姿态、关节完成标记、IMU 状态恢复步骤，只读恢复不会调用进入或重新居中。已有串口配置在后台只读 Probe，成功后可直接下一步；下一步再读一次确认连接，未修改配置时不调用保存。

API 86 同步上游的坐姿动作与合唱协议。Studio 注册模型时会传递 manifest 的 `entry_pose`，沿用原版的起始姿态解析规则；动作启动时的姿态约束见 [robotd 设计](robotd-design.md)。

## 标定

首次装机向导按以下顺序进行，当前协议版本 95，robotd 与 Studio 必须同时更新：

1. **串口验证**：同一配置框内点击“保存并验证”，先保存硬件配置，等待端口重连后由 `probe`
   在控制线程只读验证实际舵机响应。成功只显示舵机数量，不展示第一步的关节读数表。
   需要重启的新驱动不验证旧总线，保存失败也不会继续探测。至少一颗有效应答即可进入下一步；
   不依赖普通控制的 bus ready 或 RL/IMU 就绪。串口/驱动变更会清除验证状态，验证过期需重试。
   第一屏可通过任一舵机确认串口，完整摆姿采集仍要求 15 颗全部在线。
2. **模型零位（API 93）**：打开页面不使能舵机。点击“开始零位调节”后，
   `zero_offsets_prepare` 读取实际偏移并清理易失圈数，以当前位置建立固定基准，进入保持模式。
   页面以紧凑列表提供小滑块及输入框；滑块拖动直接更新目标，输入框仅回车或点击确认后移动。
   网页串行发送并合并同一关节的未发送目标，不积压过时位置；仅零位编辑允许替换自身的在途目标。
   `zero_offset_preview {id,offset}` 以本次起点计算绝对目标，重复预览同一偏移不累加；
   预览只写目标位置，不写偏移寄存器，不依赖尚未确认的方向及限位。调节期间禁止跟随和其他运动入口改写目标。
   全部关节摆到模型全 0° 姿态后点击“保存零位”，`zero_offsets_save` 更新 RAM 偏移并验证，
   保留各关节当前保持/卸力状态，将结果写入检查点。初始化完成前不永久写入 EEPROM；
   退出会恢复原硬件参数，重新进入时可恢复已保存草稿，且不自动恢复运动。
   未确认的编辑基准及已预览候选保存在检查点，刷新可继续；重新进入会话仍需显式开始，
   才启用保持。P 沿用硬件页的全局正常 P，输出遵守调试 80% 和每关节更低上限。
   XL330 的零位页保留但不可编辑，可直接下一步，膝盖固定偏移 −512、其他关节 0。
3. **方向与限位**：按嘴部、头部、颈部、左腿顺序引导，右腿可镜像生成或单独修正。
   已保存方向优先，未设置时预填正向。标题下使用正向/反向分段选择器；右侧仅一个校准按钮。
   点击后记录当前起点，提示沿模型演示方向旋转；确认根据差值填入方向，不要求从标准零位起转。
   切换关节或其他操作退出采样。相机聚焦当前关节，并从对应一侧沿旋转轴观察；髋偏航从正前下方观察。
   限位按仿真关节角预填，单个“记录当前限位”按钮根据相对标准姿态的方向更新对应端点；
   “重置限位”只恢复当前草稿的仿真预设。默认预填全部关节的方向与限位，无需逐颗操作；可在顶部选择关节修改，下一步统一暂存。
   左腿按各自标准位置生成右腿镜像，推导项明确标记，不当作右腿独立实测。
   初始化期间只更新 RAM 与草稿；最终完成统一永久写入偏移和限位。已初始化后的硬件调试按单关节保存，成功提交的关节不会在退出时撤销。
4. **身体 IMU**：按整只鸭子的直立、前倾、左倾图示依次摆放，摆到示意姿态后点击校准。每次使用最新一帧新鲜原始四元数并保存重力方向；第三次自动计算并保存传感器到身体的安装方向。前倾定义前向、左倾交叉校验左右，不要求用户填写四元数。已有安装方向可直立调平并保存。重新采集较早姿态会清除后续结果，未完成时不能 Finish；错误采样不改变舵机输出。
身体 IMU 页直接提供“完成标定”：由驱动提供反馈单位，并校验完整标定；先卸力再永久提交并重新打开普通控制，运动仍需另行启用。

新一轮标定的中间结果保存在独立检查点，`commissioning_joint_calibrated` 和
`commissioning_mirrored` 记录完成状态及推导来源。刷新及重启恢复已保存草稿，页面定位第一个未完成步骤。IMU 已保存而零位未完成时定位零位页。只读恢复不居中、不使能；显式 Enter 核对驱动/型号/固件/模式，再恢复已确认参考坐标，未确认临时中位不自动恢复。
只有最终完成才提交硬件及正式配置并清理检查点，旧的已保存配置仍可在重启后读取。失败请求不能使向导前进。
模型关节的轴原点 `zero_ticks` 固定为 2048，通过每颗舵机的 `offset_ticks` 将安装零位归中；不要求该轴原点位于可到达的机械范围内；
运动目标仅检查协议允许的取值范围；实际机械角度限位由舵机寄存器执行，主控不再按配置区间拦截保持、跟随或指定目标。

左腿关节保存时按模型的左右镜像关系自动生成对应右腿：模型角度符号相反，编码器参考位置
使用右腿在第二步的自身采样，端点按相对角度映射，不直接复制左腿的原始数值。
相同舵机和对称安装轴方向是假设，右腿方向标记为镜像推导并在页面注明；
可单独选择任意右腿关节重新采样校正，不声称其方向已经独立实测。

在 `commissioning_pending` 下，专用的 `FollowPosition` 只由控制线程的实测位置跟随路径生成，
允许先摆姿而不依赖未知的软件限位；该操作不作为前端任意位置命令暴露。
普通 `position`、`home` 和策略仍须完整方向与限位。低输出跟随不替代机械止挡或实物支撑。

原调试页的 `capture/save` 与单关节 `set_zero` 保留。`set_zero.ticks` 是当前坐标系中希望作为模型 0° 的位置，保存后该点对应 2048。正常已归中的配置只修改选中关节的偏移，同时平移该关节机械限位与参考采样；保留其他关节、IMU 和未知字段。普通 `settings` 只能修改方向和限位，不能绕过持久化入口修改零位或偏移。保存前退出保持／跟随并清除旧候选、采样和运动目标；成功后保持卸力，不自动恢复输出。

### 硬件中位与持久提交

网页关节 0° 对应位置寄存器 2048。标准姿态包含非零模型角度，不能把 `DEFAULT_POSITION` 解释成所有关节都在 2048。飞特在明确开始新标定时建立临时中位；过程仅写 RAM，已有绝对偏移不累加。异常多圈反馈须在扭矩关闭、输出上限为零时清理，再建立有效单圈目标，详见[飞特硬件](feetech-hardware.md)。保存标准姿态不卸力、不重写偏移或目标。

飞特最终提交限定已核对的 HD1910 型号 7946、固件 3.46、模式 4，卸力和零输出验证后将 55 置 0，依次强制写偏移 31～32、最小/最大角 9～12，延迟并回读每个寄存器，再锁回 55=1。即使 RAM 已等于期望值也执行持久写入。XL330 保留原版固定 Homing Offset，仅写有变化的 48/52 最大/最小角度限位；方向仍由主控转换，不改 Drive Mode。

正常启动不重放主控偏移或限位。飞特构造器只读核对硬件，发现单圈目标范围外的反馈则转入受限标定，绝不将该读数直接下发为目标。旧格式配置不会自动迁移到 EEPROM；需要重新完成向导。持久提交已具备离线故障测试，但实机断电保持和内部限位执行仍须在有支撑的设备上验收，串口写入读回成功不等于机械安全验证。

API 85 将调试 IMU 采样计数改为可空：飞特提供真实计数，XL330 原协议没有计数字段，返回空并使用原始反馈冻结检测。robotd、Studio 和 IPC 客户端需同时更新。

## 默认网页服务

正式发布、开发发布、本地 dev-push 三条路径均打包 `bin/studio`、`systemd/studio.service` 和 `systemd/sysusers.d/studio.conf`。服务默认监听 8080，由安装钩子和安装脚本启用，更新器从随包服务文件自动推导重启列表。Studio 没有独立硬件权限；缺少标定时显示引导，由 robotd 的装机状态限制普通控制。

mediad 的 unit 改放在 `optional-systemd/`，避免自动启用或在每次升级时重新启动。安装钩子在启动 Studio 前停用旧机器已有的 mediad。音视频、WebRTC 和旧网页仍在 mediad 中，未迁移到 Studio。该变更只调整仓库发布配置，不自动操作已连接的开发板。


## 伙伴版页面与控制

采用已确认的伙伴版视觉，操控、动作库、自主行动、硬件调试、配置分别路由。所有页面最少铺满屏幕，短页 footer 位于底部。操控页使用剩余视口高度，不按固定比例撑出纵向滚动；状态集中于控制列，伙伴提示浮在预览底部、可关闭并在本次浏览器会话保留。

操控页的 3D 预览用 `robot.state.joints` 驱动关节，用 `robot.state.imu.quat`（身体到世界、`[w,x,y,z]`）驱动躯干根节点。先验证有限且非零并归一化，且实时帧新鲜、`robot.health.imu` 已就绪、未缺失、连续失效块少于 25 才更新朝向；异常时保留最后有效朝向并提示，未收到有效 IMU 时只有关节姿态。地面和观察相机不随身体旋转；重置视角不重置 IMU。航向以传感器开机参考为准，不代表绝对北向，也不推算平移。头部由关节链驱动，不叠加头部 IMU；调零页保持固定标准参照。

视频模式隐藏 3D 的重置/展开按钮，使用视频原生控件。操控页快捷动作取 `robot.policies` 的已加载动作和 `robot.skills.built_in` 的可用内置能力，策略未启用或无已加载动作时显示空状态，不把配置表里的默认动作当成已就绪模型。原版动作显示中文名称，发送请求仍使用原始标识。

`/api/session` 为同源 WebSocket，绑定一条长期 robotd 连接，白名单转发已存在的控制/订阅/配置方法，最大单条浏览器消息 16 KiB。10 Hz 订阅实测关节姿态；摇杆每 50 ms 发送一次连续意图，幅度与临时速度上限线性相乘，斜向输入归一化。松手、取消、窗口失焦、隐藏页面、路由离开、全局停止均清零本页摇杆；调试模式下顶栏改为“调试：全部卸力”并在操作前确认，避免将普通停止与卸力混淆；重连不重放运动。断连后不再转发，最后指令由 robotd deadman 过期。浏览器失去心跳 10 秒后桥接退出。持续运动会校验反馈新鲜度，超过 1.5 秒停止发送。

当前控制来源从 `move.source` 展示，不声称独占其他客户端。电量读取 `robot.health.battery`，保留 2S 电压估算的限制；请求往返不是视频延迟；没有数据显示未知。身体状态沿用已摔倒/被抱起/低增益报告，不把“未摔倒”称为“平稳”。`media.js` 按既有 mediad/gst 信令协议连接局域网 WebRTC 视频，浏览器连接 Studio 同源 `/api/video`，由 Studio 转发到本机回环地址的视频服务，默认 `ws://127.0.0.1:8443`；页面不提供地址编辑，也不读取旧浏览器自定义地址。仅在明确点击连接后建立媒体会话，切回 3D 或离开页面会关闭。mediad 仍为可选服务，不由 Studio 启动；连接失败明确报告，不显示示意视频。本版不接入远程账户/中继。自主行动只保留入口，不提供伪造任务、日志或 LLM 调用。

## 本地动作库

`studio/src/library.rs` 唯一管理上传文件。默认 `/var/lib/microduck-studio/actions`，可由 `--library-dir` 指定；unit 使用 `StateDirectory=microduck-studio` 提供目录写权限，保持 ProtectSystem 等限制。robotd 读取世界可读的模型，网页服务没有舵机或配置目录写权限。

导入必须同时选择 `.onnx` 和 `manifest.json`。页面显示名称、描述、类型、时长、适用策略，并支持完整 JSON 编辑；未识别字段原样保留。支持 constant 编码的 episodic 动作、walk/stand perpetual 策略、posture_flag 编码的 sitstand 和 phase 编码的 ground_pick。单次动作可选 kick_left、kick_right 或 roulade 槽位；持续策略必须声明适用槽位。详细 manifest 契约归 [policy-manifest.md](../policy-manifest.md) 所有。

策略绑定位于动作库「策略」页签，与「模型」列表分开。下拉框按槽位、类型和指令编码筛选，显示别名或模型名称，不显示设备路径。多个模型可以声明同一槽位，运行端每个槽位绑定一个。选择只编辑页面草稿，底部统一“确认”通过 `robot.loadPolicy.bindings` 提交完整槽位映射，一次保存并触发一次重载；等待运行端确认整组加载后才报告成功。行走模型必需，未指定的可选槽位写为 `none`，不会引用缺失的默认模型。缺失提示明确命名模型；只有实际存在的默认文件才显示“使用项目默认模型”。有未提交更改时禁用试运行，确认后可逐项试运行已经绑定的模型。此接口需要 robotd 与 Studio 同步更新到 API 91。

单次动作收藏与所有模型的显示别名存放在各动作目录的 `studio.json`，由 `/api/actions/{id}/favorite` 和 `/api/actions/{id}/alias` 原子保存，使用与模型导入相同的同源限制和设备端互斥锁。两项互不覆盖，也不写入训练 manifest；空别名回退到原标识。操控页显示已收藏的模型，未注册或路径不匹配的动作禁用，调用仍发送原 manifest.name。

操控页的启动开关读取 `robot.policies.control_enabled`，不以模型配置的 enabled 代替运行状态。开启调用 `robot.enable`，关闭调用 `robot.relax`；摇杆、平移和动作仅在控制开启且设备就绪时可用。固定动作与收藏动作分区，sit_toggle 按 sitting 状态显示坐下或起立。预览相机正俯仰表示地板上方，默认约 17°，可拖动范围 −30° 至 70°。

HTTP API：`GET /api/actions` 列表；`POST /api/actions` 原子导入；`PUT /api/actions/{sha256}/manifest` 校验、备份并保存说明。导入 body 为 4 字节大端 JSON 长度、UTF-8 manifest、ONNX 三段，浏览器直接传 Blob，避免模型 Base64 膨胀。manifest 上限 64 KiB、ONNX 上限 32 MiB；不接收客户端路径。存储键为模型 SHA-256，同模型重复导入拒绝并提示编辑已有说明。先写暂存目录、调用既有 `duck_control::policy::validate` 验证 ONNX 接口，成功后原子发布；失败清理暂存，不生成已安装项。设备需要既有 ONNX Runtime；缺失时报告原因，不能跳过模型检查。

导入/保存不启用任何动作。单次动作须显式经 `robot.setSkill` 注册，之后才可确认试运行；持续策略须显式绑定 `robot.loadPolicy`。`robot.skills` 是可编辑的配置记录；操控页结合 `robot.policies` 的启用状态与动作名以及实时健康反馈显示快捷动作，不把关闭策略时的默认配置当作可执行动作。列表不在网页写死。移除自定义配置经 `robot.removeSkill`，原版动作恢复默认、模型文件保留。修改 manifest 不修改已注册配置或运行中的策略，需重新注册/绑定。预览插画只是动作图标，不是由模型推演出的动作；3D 只展示实测状态。

硬件选项通过 robotd 的 API 和配置文件管理，机制归 [飞特硬件说明](feetech-hardware.md)；当前协议版本 76，部署须同时更新 robotd 与 Studio。方向与限位在配置页编辑，按原契约先应用会话，采集保存零位时写入设备配置。操控偏好仅保存于当前浏览器并明确标注，不冒充 robotd 的持久化参数。


## 外设配置

Studio 的硬件页通过 `robot.peripherals` / `robot.setPeripherals`（IPC API 73）读取及原子保存
麦克风、扬声器、摄像头选择。它们分别写入 `[audio] microphone_device`、`speaker_device`、
`volume` 和 `[media] camera_device`、`quality`。未设置的设备选择沿用既有板级默认；明确填写的
ALSA PCM 不进行缺卡回退。任一选择为 `none` 只关闭对应通路；摄像头关闭时不打开设备、不连接
模拟相机，也不生成测试图。明确保存的麦克风、扬声器选择各自决定是否启用；`[audio] enabled`
仅为没有独立选择的旧配置提供默认值。旧配置禁用的通路在接口中显示为 `none`，用户选择设备即可
启用该通路，不需要另行修改隐藏开关。明确选择非 `none` 摄像头时，同一保存事务将
`media.source` 设为 `camera`；仅修改音频或选择 `none` 不改写原有视频来源。

列表来自 `/proc/asound/pcm`、声卡 ID 及 `/sys/class/video4linux` 元数据，不通过打开设备来探测；
保留未枚举到的已选标识；网页音视频设备仅提供下拉选择，串口仍允许手动输入。列表中的 available 表示系统枚举存在，不保证可成功采集
或播放。音量只写已支持的硬件混音器；无法驱动所选 PCM 的混音器时保存配置并明确提示。

这些接口返回的是保存值，不是硬件已生效的断言。音频配置与 robotd 启动快照不同则列出 robotd
重启需求；mediad 尚无活动配置查询接口，因此不将未知的活动状态断言为待重启，
只通过提示说明摄像头变更后需要重启 mediad。
页面不自动重启服务。robotd 在 Linux 上检查运行中的 mediad 的 `/proc/*/cmdline`，发现明确的
`--camera-device` 时锁定摄像头节点编辑并说明覆盖值；进程未运行或 `/proc` 不可读时无法观察该覆盖。
mediad 始终优先使用自身明确的命令行节点覆盖。

麦克风选择配置现有的听觉/抚摸检测采集工作线程；它不新增 WebRTC 音频、录音试听或测试音。

## 调试保持的输出限制

固定保持先卸力并读取当前目标，使用全局正常 P，按每关节原始上限与调试上限 800 的较小值使能。
800/1000 表示驱动输出上限 80%，不是实测轴端扭矩。退出调试先确认卸力，再恢复逐关节原始上限。
柔顺跟随、软跟踪及 `follow_limit` 已在 API 94 删除；持续高负载保护见本文末尾。

## 偶发舵机故障的诊断日志

飞特串口层在内存中保留每颗舵机最近 6 次正常的 56..70 寄存器反馈及相对时间，
正常采样不写日志、不增加串口请求。首次异常、错误类型改变时输出 `feetech_diagnostic`：
舵机 ID、寄存器地址、返回状态、原始 payload 十六进制、可解析的反馈和之前的正常记录。
位置、速度、电流和负载原始值保留，不能直接将负载或电流当作实测外力矩。
相同错误每 5 秒最多再记录一次；对应寄存器读取恢复时记录故障持续时间、失败次数及首个正常返回。
这些时间是采样观察到的区间，不是固件故障发生/消失的精确时刻。

调试控制因异常触发全部卸力时，另以 `servo_debug_diagnostic` 记录卸力前的模式、P、
跟随输出上限、目标位置、反馈年龄及关节读数。诊断不会改变异常处理、启用自动重试或自动恢复扭矩。
日志随 robotd 输出进入 systemd journal，继承其保存和轮转策略；更新后的程序才具有这些记录。
复现后导出完整上下文（不只过滤报错行）：

```bash
sudo journalctl -u robotd -b --since '15 minutes ago' --no-pager -o short-iso > /tmp/robotd-servo.log
```

## 从临时实验迁移

原临时 Python 实验已迁移至 `robotd/src/servo_debug/follow.rs`，离线状态机与总线调用回归测试
随 Rust 项目运行；`scripts/feetech-follow-test.py` 和对应 Python 测试已删除。
实际使用网页调试中的“柔顺跟随”，不再暂停 robotd 或另开串口脚本。
网页逐关节显示柔顺状态与实际输出上限；状态切换和异常进入 robotd journal。
柔顺跟随本身不写 EEPROM；标定持久化由上述独立提交事务负责。

API 87 新增 `imu_pose_capture {pose: upright|forward|left}` 和 `imu_calibration`、`calibration_checkpoint`、`reference_prepared` 状态，robotd、Studio、IPC 客户端需一并升级。推导由 `duck-control/src/imu_calibration.rs` 负责，采样由 `robotd/src/servo_debug/imu_flow.rs` 负责。检查点不替代写前恢复日志，损坏或身份不符时禁止恢复与普通运动。

### 重新标定与旧主控文件

0.23.14 起，进入未初始化设备的调试时，从实际舵机寄存器读取全部偏移并建立事务草稿。旧主控文件的零位、偏移、编码器限位及对应的旧坐标采样不参与校验或下发；保留关节方向、IMU、单位和附加元数据。只有独立、身份匹配的检查点可以恢复本轮编码器标定。读取及进入不会设置临时中位或使能，仍由“开始校准”明确启动。重新标定不要求用户删除旧文件或补填 null。

临时中位读写处于卸力状态，整条总线回读期间允许 ±16 刻度（约 1.4°）的小位移；超出仍保持卸力。该容差仅用于临时坐标准备，不放宽偏移寄存器回读、单圈目标范围或标准姿态稳定采样检查。

### 关节暂存和主动限位预览（API 88）

“暂存本关节”只保存当前临时坐标下的方向、轴零点与限位，不卸力、不修改偏移、不改变保持或跟随目标。新限位不使已保持的关节自动移动回区间。完成时才将草稿归中到 2048 并统一持久写入；重启可恢复尚未归中的本轮检查点。

限位输入旁的“移动到此”通过 `move_to_limit {id,ticks,min_ticks,max_ticks}` 明确触发单关节运动，不保存或标记关节完成。要求已采集标准姿态、保持已启用、新鲜健康回读，以及当前值/目标在协议单圈范围 0～4095 内，不重复按机械限位区间拦截。每颗舵机实例拥有明确的 Off/Hold/Moving 控制状态及自己的目标/进度。主动运动只接管对应实例，其余舵机继续各自的固定；可同时向不同舵机下发目标。直接下发最终目标，由舵机自身位置闭环执行；回读只监测进展与到位，到位容差为 24 个编码器刻度（约 2.1°），完成后该实例以当前位置恢复先前的保持。持续负载绝对值超过 60% 达四秒或超过总时限会停止并卸力。对某颗关节卸力只取消它自己的目标；全部卸力、退出或严重总线故障取消全部目标。内部 `CommissioningPosition` 保留型号、模式、偏移就绪及硬件范围保护，不复用被动跟随的目标状态。robotd、Studio 与客户端随 API 88 一并升级。

全局 `mode` 保留批量调试操作上下文，不代表各舵机的实际模式。`Controller` 统一持有并调度舵机实例、串行访问共享总线；控制状态和目标存于各实例，不使用全局当前运动舵机索引。`joint_states` 是从实例生成的只读快照：每项包含 `id`、`mode`（off/hold/follow/moving）和 `target_ticks`。`joint_mode {id,mode,p?}` 单独设置该舵机的卸力/固定/跟随；顶部模式按钮批量设置。网页列表和限位预览按目标关节状态判断可用性，不能用全局 `moving` 禁用其他关节。单独微调零位涉及整条总线的配置应用，仍须全部卸力；不因新增并行运动放宽该前提。

单关节模式切换未指定 P 时保留该舵机当前增益；批量 P 调整使用 `gain`，不重建模式或取消已有运动。模式混合时顶部显示“独立控制”，各行展示实际状态和目标。

### 模型零位与标准站姿（API 89）

飞特新一轮调零使用 `zero_reference_capture`：图示为全部关节模型角度 0°，采集姿态也按全 0° 解释。方向确认后用该参考角计算轴零位；最终写入 EEPROM 时将模型 0° 归中为 2048。检查点同时保存 `commissioning_reference_angles`，恢复旧检查点时仍沿用其标准站姿参考，不能把旧采样重新解释成零角。原 `reference_capture` 保留明确的标准站姿采集语义。

标准站姿仍为 RL 的 `DEFAULT_POSITION` / `HOME_FRAME`，不修改训练、策略输出或模型限位。完成标定后，调试状态栏的“回到标准站姿”调用现有 `home`。关节读数表逐行提供以模型零角为基准的角度输入和“前往”，仅命令对应舵机；先换算为协议范围内的编码器目标，调用独立运动状态。全部关节卸力时不自动启用输出。

### 仅依赖零位的归零（API 90）

顶部“回到 0 位”使用 `return_zero`，优先取已建立的模型轴零位，否则使用明确以全 0° 采集的参考读数；旧版标准站姿读数不能直接当零位。它不依赖方向和软件机械限位，仍要求调试已开启、目标和当前位置位于单圈寄存器范围、健康新鲜反馈及保持已启用。目标进入各自舵机的 Moving 实例，直接下发，不开启额外力矩、不改偏移或舵机硬件限位；到位容差为 24 刻度。标准站姿按钮独立保留。

鸭嘴预览的正向转轴已反转，正角度代表张嘴；这是可视化轴定义，不自动改动 34 号舵机的安装方向标定。

方向校准采样期间，演示只沿采样约定方向旋转一次并保持，不播放回程，避免用户跟随回程却被按正向样本判定。头颈转轴沿用 RL 模型：30 号正角使嘴端抬起，31 号正角使嘴端降低；界面安装方向与内部编码器换算符号的关系见下文。


界面中的舵机“正向／反向”表示安装是否符合 RL 标准装配，不表示原始编码器增减。
后端 `direction` 仍保存实际编码器到模型角度的换算符号，角度、限位和运动使用该符号，
界面选择时才与标准装配极性相乘转换。
标准装配极性依据 [复刻项目逐颗实测方向表](https://github.com/fanhao375/microduck-replica/blob/master/tools/servo-web/directions.json)
及其[踩坑记录](https://github.com/fanhao375/microduck-replica/blob/master/踩坑记录.md)：
HD1910 的位置计数方向与 XL330 相反，原参考 15 颗均为 -1。
Studio 的 14 个训练关节已逐项比较预览模型与 RL `robot_walk.xml` 的零姿态世界旋转轴，
归一化点积均为 +1；正向箭头遵循同一轴的右手定则。右腿演示符号为 -1，采样结果再还原模型正方向，
左右镜像继承有效换算符号，不额外叠加编码器负号。

| ID | 关节 | RL 零姿态正轴（X 前、Y 左、Z 上） | HD1910 标准换算 |
| --- | --- | --- | --- |
| 20 | 左髋偏航 | -Z | -1 |
| 21 | 左髋侧摆 | +X | -1 |
| 22 | 左髋俯仰 | +Y | -1 |
| 23 | 左膝 | -Y | -1 |
| 24 | 左踝 | +Y | -1 |
| 30 | 颈部俯仰 | -Y，抬起嘴端 | -1 |
| 31 | 头部俯仰 | +Y，低头 | -1 |
| 32 | 头部偏航 | +Z，向自身左转 | -1 |
| 33 | 头部侧摆 | -X | -1 |
| 34 | 嘴部 | 自定义 -Y，张嘴；不在 RL 的训练关节内 | +1 |
| 10 | 右髋偏航 | -Z | -1 |
| 11 | 右髋侧摆 | +X | -1 |
| 12 | 右髋俯仰 | -Y | -1 |
| 13 | 右膝 | +Y | -1 |
| 14 | 右踝 | -Y | -1 |

嘴部不能直接照抄原表：原参考页面补的嘴轴为 `jaw_soft` 局部 +Y，
本项目经用户确认改为局部 -Y（正角张嘴），因此其基准要反转一次，得到 +1。
XL330 保留既有 +1 界面基准，本次没有推定或修改其现有安装标定。
此显示调整不重写既存标定数据，也不改变 RL 模型轴或方向采样算法。


显式移动不对目标或反馈重复执行软件机械限位检查，也不因惯性过冲越过软件端点报错卸力。
限位配置在写入寄存器前仍校验数值与顺序，运动反馈及目标的单圈协议范围检查保留；
到位容差为 24 刻度；四秒位置停滞检查已删除，改为持续负载保护，整体运动预算独立保留。

调试模式的固定保持、柔顺保持与显式移动上限默认为 800/1000；手推触发后仍为 40/1000，不随保持上限提高。到位容差为 24 编码器刻度。

单关节模式切换右侧提供“回到 0 位”，只提交该 ID 的零位位置；可以使用已采集的全零参考，不要求先完成方向或限位标定，不自动使能卸力关节。关节列表将最小、最大位置合为限位范围，前往目标和运行模式集中在末尾，扭矩状态与模式操作同行。向导安全限位两项并排，按钮统一为“移动到此”。


调试中纯过流状态 `0x08` 使用短暂故障宽限，不因首次异常卸力：异常期间保留输出、暂停新目标，
连续第 3 个异常回读帧或持续满 200ms 才卸力；完整健康回读会清除该故障提示，不自动重新使能已卸力关节。
已有纯编码器 `0x02` 柔顺容错保留；组合故障、通讯失败或缺失关节仍按故障处理。
故障状态的卸力通路仅允许忽略型号（3）、扭矩开关（40）、输出上限（48）读取应答的状态位，
仍检查数据长度、协议校验与型号。只有扭矩开关确认关闭后才允许被动恢复输出上限；普通使能和运动仍严格检查状态。
已确认全部卸力时，即使坐标事务清理被设备故障阻挡，也可退出调试界面：保留恢复资料并将正常控制锁在装机状态，
下次显式进入再恢复，不把未清理的坐标交给策略。通讯失败导致扭矩是否关闭不明时仍报告“卸力未确认”。


身体 IMU 姿态采集及直立调平只使用最新一帧（500ms 内）的有效单位四元数，不要求样本数量、
等待两秒、角速度接近零或历史姿态不变。仍验证图示姿态的几何关系和采样有效性，不写舵机或改变输出。
装机向导不再要求用户填写速度、电流换算值。HD1910 HLS 固件按厂商内存表 58/69 号寄存器
分别采用 0.732 RPM/unit（0.732 × 2π / 60 rad/s/unit）、6.5 mA/unit；来源：
[飞特 HLS 内存表](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-hls/)。
这些是协议单位，不是标称最高转速、额定电流或标定测量。已有明确配置保留，缺少时使用驱动固定默认值；
正常反馈电流按 BIT15 符号幅值解码后换算，不能把方向位当作电流大小。XL330 仍使用其自身固定单位。


## Global P and runtime output ceilings

The hardware settings form, including the initialization guide, owns the two global
values `policy.gain` and `safety.gain_limp`. Feetech defaults are 6 and 2; explicit saved
values are retained. Debug has no separate gain or per-joint gain editor: hold and explicit
moves use the normal value. Normal HD1910 control also uses
these two values rather than deriving additional gains for standing, skills or recovery.
Completely unloading switches torque off. XL330 keeps its existing normal-control gain
ratios and its driver-specific gain range.

Each joint's output ceiling is separately editable as 0–100%. This is a runtime register,
not measured shaft torque and not a P value. Debug hold uses the smaller of this ceiling
and the debug cap. Leaving debug restores the chosen ceiling;
a servo power cycle restores its EEPROM preset. No output-limit EEPROM changes are made.
The status reports both the chosen `output_ceiling` and the currently applied readback.
Debug mode requests no longer accept a P argument; `robotctl debug mode` uses the same
configuration as Studio. This wire change requires IPC API 92 components to ship together.

### 偏移预览的 CLI 入口（API 93）

与网页共享同一个 Controller，不直接打开串口：

```sh
robotctl debug enter --yes
robotctl debug zero-prepare --yes
robotctl debug zero-preview --id 34 --offset -120 --yes
robotctl debug zero-save --yes
```

偏移值单位为编码器刻度；例子中的 −120 仅表示参数格式，实际值应使用本机编辑基准。
`zero-save` 将候选偏移应用到 RAM，并保存主控暂存文件；保留各关节的保持／卸力状态，不写 EEPROM。只有完成标定时才统一永久写入偏移和限位。旧 `reference_prepare/reference_capture` 保留独立的手动采集语义，不能在偏移编辑期间混用。


### 调试模式简化与连续负载保护（API 94）

调试后端、CLI 和 Studio 只提供 off/hold；每关节实例状态为 off/hold/moving。
删除柔顺跟随状态机、自动软跟踪、follow_limit 请求和 FollowPosition 底层操作。
调试保持及指定目标使用全局正常 P；正常策略的卸力 P 仍由普通运行逻辑使用。
`debug_output_limit` 是调试输出上限，替代旧跟随字段；robotd、robotctl 与 Studio 需同时更新。

指定目标不再依据四秒没有位置进展退出。调试回读为每颗有输出的舵机独立计时：
反馈负载绝对值严格大于 60% 且连续四秒，触发整机卸力并取消目标。
低于或等于 60%、卸力、无效读数或超过 300ms 的采样间隔会重置对应计时。
记录触发 ID 和回读；不会把输出上限当成实际负载。硬件故障处理保留；到达目标 24 刻度容差内或移动状态持续两秒后切回 Hold。两秒到期只改变状态并保留原目标，不额外写位置、P 或扭矩，不报错或卸力。

Studio 的调试请求串行排队，不再使用全局 busy 禁用其他按钮或淡出整块页面。
滑块只保留同一关节最新的未发送目标；输入框仍须回车或确认按钮后才提交。
零位列表展开状态独立于读数新鲜度，读数暂时失效保留页面与输入，不卸载列表或模型。
不显示移动中提示，内部运动状态继续供调度及数据校验使用。


## Current commissioning lifecycle (RAM until Finish)

This lifecycle supersedes earlier descriptions of independent zero EEPROM commits.

| Event | Servo RAM | Host checkpoint | EEPROM |
| --- | --- | --- | --- |
| Open page / read status | Read only | Restore progress on first load | Unchanged |
| Enter debug | Unload; apply confirmed checkpoint offsets; open HD1910 limits to 0..4095 | Retained | Unchanged |
| Start zero adjustment | Hold the freshly measured pose; rebuild editor anchors | Reset direction/limit progress when starting a new zero | Unchanged |
| Adjust slider / confirm input | Send explicit position in the current frame | Store candidate edits | Unchanged |
| Stage zero | Apply absolute offsets in RAM, preserving each joint's hold/off state and refreshing its goal in the new frame | Store confirmed offsets and reference 2048 | Unchanged |
| Return Zero | Move explicitly to 2048 using the applied RAM offset | Unchanged | Unchanged |
| Stage direction / limits | No angle-limit writes while debug remains active | Save each joint, including mirrored peers | Unchanged |
| Exit incomplete setup | Unload; restore the pre-session RAM registers | Retain confirmed progress | Unchanged |
| Re-enter / restart | Restore confirmed checkpoint offsets only on explicit Enter; never automatically enable torque | Resume saved steps | Unchanged |
| Finish | Unload, write and read back the complete calibration | Retire checkpoint after successful verification | Persist offsets and limits together |

RAM offset application pauses only the joint whose coordinate changes, installs a fresh
holding goal in the new frame, then restores that joint's previous torque state; other
joints retain support. Failures unload and leave a recoverable volatile transaction.
Persistent and volatile transaction flags are separate: an interrupted RAM operation must
never invoke EEPROM rollback. A confirmed checkpoint remains the source of truth after
an incomplete Exit, even though RAM is restored while debug is inactive.

The first page load may restore the first unfinished step. Manual Next only advances one
page, preserving saved values. XL330 skips adjustable zero offsets and retains its own
fixed-zero behavior; HD1910-specific volatile offset/limit operations do not run on XL330.

正常控制处于 `Bringup::Limp` 时不写目标位置、P 或输出上限；退出调试、关闭控制或重新启动后，仅明确 init/enable 才恢复位置输出，防止 HD1910 写目标重新使能力矩。


### 第三步默认方向与限位（2026-12-08）

零位编辑沿用现有实现。第三步一次展示全部舵机，不再逐个采样方向、逐个确认：未设置的安装方向默认“正向”（对应驱动的 RL 标准编码器方向，飞特为 -1），限位预填仿真角度；已经确认的方向和限位重新进入时保留。每个卡片分为舵机信息与调整控制，包含零位偏移、零位刻度、当前位置、模型角度、P/电压/温度/负载，以及方向、限位、目标滑块/确认输入、保持/卸力、回零和输出上限。删除向导下方重复的关节读数表。

点击“下一步”先验证全部草稿，再通过现有 joint_calibration 逐项暂存本轮需要变更的设置，不要求用户逐颗操作，不发送运动、不改零位、不写 EEPROM。限位输入中的半成品仍显示，仅保存时报告无效草稿。滑块串行发送并合并每颗舵机尚未发送的旧目标；同一舵机仅能更新自身的限位预览运动，不能抢占普通目标、全局回位或零位编辑运动。两秒状态回 Hold、持续负载保护均保留。
