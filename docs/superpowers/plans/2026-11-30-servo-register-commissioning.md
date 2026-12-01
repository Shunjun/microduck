# 统一舵机寄存器标定 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 统一 XL330/飞特引导，方向留在主控，飞特偏移和两类舵机支持的角度限位在舵机持久保存。

**Architecture:** robotd 独占总线并管理临时标定、恢复日志和最终提交，驱动提供型号能力与寄存器读写。Studio 使用共同状态机；零位编辑能力是显式差异。模型范围与演示符号作为可追溯的共同数据，安装方向不写电机相位。

**Tech Stack:** Rust、现有 rustypot 串口接口、React/TypeScript、shadcn、现有 Node test runner。

**Spec:** `docs/superpowers/specs/2026-11-30-servo-register-commissioning-design.md`

## Global Constraints

- 不擅自启动开发服务、不操作实机 EEPROM；需实机验证的项目独立记录。
- 兼容代码使用 `//Compatible`，前端超过三个属性的 props 使用命名类型，不增加组件专属全局 CSS。
- 不改变原版 XL330 的固定膝盖偏移 -512。
- 初次未设置方向默认正向，已有值保留；预设限位不触发实机运动。
- 单次采样最小位移沿用 8 编码器刻度，动画/箭头/识别使用相同符号。
- 不将寄存器可表示范围或写入成功等同于内部限位实际生效。

## Review Focus

- 校准中点击其他操作、键盘激活按钮、切换关节或退出调试，旧起点均失效。
- 左右对称演示不等于两腿安装方向相同；方向变化后限位换算正确。
- 中位不等于标准姿态所有关节均为 0 rad，默认限位按模型零角换算。
- 写 EEPROM 中断或主控提交失败时禁止运动，不能留下旧完成标志。
- 已有 XL330 运行与飞特配置迁移不会无提示地覆盖硬件寄存器。

---

### Task 1: 统一模型范围与初始化元数据

**Files:** `duck-control/src/model.rs`、新增 `duck-control/src/servo_calibration.rs`；`duck-ipc-proto/src/lib.rs`；`robotd/src/hardware.rs`；`studio/frontend/src/lib/model.ts`。

**Interfaces:** 新增 `ServoCapabilities { editable_zero, persistent_limits }`；公共角度预设使用关节顺序的 `[(f64,f64); NUM_JOINTS]`。持久限位能力不能仅凭协议名开启，需包含具体模式支持判断。

- [ ] 补充测试：方向缺失解析为 +1，已有 -1 保留；预设来源及关节顺序匹配当前训练模型；标准姿态换算和端点排序正确。
- [ ] 运行上述测试确认新增行为失败，再实现统一数据与参数解析；硬件偏移/限位以读回值建立运行态。
- [ ] 为旧配置提供明确的待迁移状态，不自动覆盖舵机；运行测试通过后检查 IPC schema 和版本同步。

### Task 2: 寄存器持久化与可恢复事务

**Files:** `duck-control/src/feetech1910/offset.rs`、新增 `duck-control/src/feetech1910/calibration.rs`；`duck-control/src/xl330/bus.rs`、新增 `duck-control/src/xl330/debug.rs`；`robotd/src/servo_debug/hardware_zero.rs`、`draft.rs`。

**Interfaces:** 各驱动提供完整配置快照的读取、在卸力状态应用以及逐寄存器读回验证；robotd 事务记录原值、目标值、逐颗完成进度和驱动身份。应用与恢复通过同一接口执行。

- [ ] 用总线替身测试：身份/模式错误零写入；解锁、持久写入、锁回、旧目标处理及卸力检查顺序正确；任一步失败不可报告成功。
- [ ] 写前日志测试：首个硬件变更之前日志必须持久保存，旧完成状态失效；进程重启、半批写入、主控提交失败均可恢复。
- [ ] 实现飞特偏移/限位持久提交，保留临时偏移与取消恢复；XL330 仅修改所需限位，不清固定偏移。
- [ ] 运行驱动与 robotd 事务测试；将未确认固件的掉电保持/限位执行标记为待实机验证，阻断该组合最终完成。

### Task 3: 共用调试和初始化生命周期

**Files:** `duck-control/src/io.rs`、`servo_debug.rs`、`xl330/driver.rs`；`robotd/src/hardware.rs`、`main.rs`、`servo_debug/commissioning.rs`、`follow.rs`、`servo_debug.rs`。

**Interfaces:** 两种驱动使用现有 `RobotIo::servo_debug` 请求族，扩展必要的能力和提交请求。XL330 反馈、目标、速度都通过主控安装方向映射，限位按寄存器坐标处理。

- [ ] 补充测试：XL330 可回读/校准方向/提交限位，零位步骤跳过；默认方向不影响既有原版配置。
- [ ] 补充测试：飞特显式重新标定清旧偏移且不累加，刷新不重复清零；取消恢复；退出调试和升级仍使用已有会话保护。
- [ ] 移除以“飞特配置存在”作为全部初始化依据的分支，改为统一完成状态与驱动能力；正常控制从硬件读取偏移/限位，不重放旧值。
- [ ] 执行受影响 crate 测试及编译检查，确认正常控制和假硬件流程均通过。

### Task 4: 单按钮方向校准与关节聚焦

**Files:** `studio/frontend/src/components/CommissioningSteps.tsx`、`PoseView.tsx`；`studio/frontend/src/lib/commissioning.ts`、`preview.js`；`studio/frontend/tests/commissioning.mjs`、`preview-camera.mjs`、`rotation-arrow.mjs`。

**Interfaces:** 使用独立方向采样状态 `{ jointId, startTicks, demonstrationSign } | null`；缺失方向解析为 +1。采样的存在不代表已完成关节配置。

- [ ] 写测试：校准点击取新起点、确认取终点；提示精确为“按图示旋转一定角度后点击确认”；小于 8 刻度不填方向。
- [ ] 写测试：其他按钮、方向选择、切换舵机、状态失效/离开页面取消；取消后旧数据不复用，原方向不变；鼠标与键盘操作一致。
- [ ] 运行失败测试，再将校准/确认按钮放到方向选择右侧，删除旧的采样选择及起止按钮；复用现有 shadcn 组件，不改配色和组件高度梯度。
- [ ] 方向推断使用统一演示符号，左右腿镜像；选择关节时仅重新定位相机，保持拖拽方向和俯仰边界。添加对应相机数学验证。
- [ ] 执行前端测试和构建。

### Task 5: 默认限位、重置与引导推进

**Files:** `studio/frontend/src/pages/Wizard.tsx`、`components/CommissioningSteps.tsx`、`lib/commissioning.ts`、`lib/calibration.ts`；相应前端测试。

**Interfaces:** “记录当前限位”按模型角正负更新单侧草稿；“重置限位”仅重置当前关节两端草稿。最终写硬件统一交由 robotd 完成请求。

- [ ] 测试 XL330 零位可展示但不可操作、可下一步；方向与限位可编辑；方向/仿真预设不必通过采样才能保存。
- [ ] 测试单侧判定、零角附近拒绝、反向排序、左到右镜像、重置不修改方向/偏移。
- [ ] 实现单按钮采集与重置、保持现有逐关节自动推进及服务端恢复进度，移除必须手动采集两端的旧门槛。
- [ ] 测试与构建通过后，更新机制所属文档，列出实机验证清单；不自动升级设备或合并 PR。


## 执行记录（2026-11-30）

- 已实现：飞特正常打开总线时读取型号/模式/内部限位/偏移并校验；无效参数使用明确 Calibration 错误回退受限装机，传输失败继续等待。受限装机打开不重放旧 profile。
- 已实现：方向缺失预填正向；校准/确认单按钮；其他按钮/方向编辑/关节切换/读数失效取消起点；左右演示符号镜像。
- 已验证：前端 42 项测试和构建；驱动与 robotd 的回归测试。沙箱禁止 TCP 回环绑定，完整 Rust 套件需在允许本机 socket 的环境运行；无开发服务或实机写入。
- 已复核：解析错误与串口错误分类、无效配置回退入口不再应用旧偏移。
- 未完成：EEPROM 提交与恢复事务、正常运行以硬件寄存器为标定真值、XL330 调试适配、默认/单按钮限位和重置、关节相机聚焦。现有普通飞特启动仍含旧 RAM 偏移重放，不能宣称整套新初始化已完成。
- Ruling: 保留现有软件限位保护及 RAM 重放，直到持久提交/迁移闭环完成 — 当前直接移除会使旧设备坐标变化或失去保护，不把中间状态当成可发布版本。

- 用户最新收敛范围：先完成 UI/独立内存预览，暂停真实 EEPROM 和 XL330 后端实施。UI 已加入 XL330 零位页禁用/跳过、单按钮方向识别、默认限位/采集/重置、按关节旋转轴调整相机。模拟服务不启动 robotd，不访问串口。

## 后续执行（2026-12-01）

用户恢复了完整后端重构范围，上述“仅 UI”暂停记录不再代表当前实现。已实现共同寄存器快照、飞特 EEPROM 偏移/限位提交、XL330 固定零位及限位提交、device-v1 元数据、正常启动硬件真值、写前恢复日志、失败启动/运动阻止、单按钮校准与限位、按关节聚焦和正式嘴部动画。旧主控偏移启动重放入口已从 robotd 删除；保留库级显式 RAM 调试接口。恢复采用整批原值快照，重复恢复可幂等执行，不依赖逐颗进度。

离线验证覆盖硬件身份和读回错误、部分限位失败恢复、主控提交失败、恢复日志阻止启动、XL330 跳过零位及编辑方向限位、多圈反馈拒绝下发。真实 EEPROM 掉电保持、实物内部限位执行及整机运动验收尚未执行，不能用离线测试替代。
