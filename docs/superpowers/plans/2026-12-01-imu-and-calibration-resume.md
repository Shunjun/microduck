# IMU 与逐步标定恢复 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 按已确认的交互修复 IMU 1.1、自动安装方向标定和逐步保存/恢复。
**Architecture:** robotd 独占总线、做稳定采样/安装矩阵求解和持久检查点；网页只展示图例、调用操作和恢复首个未完成步骤；最终 EEPROM 仍用已有事务。
**Tech Stack:** Rust、React/TypeScript、shadcn/Tailwind。
**Spec:** `docs/superpowers/specs/2026-12-01-imu-and-calibration-resume-design.md`

## Global Constraints
- 不操作实机 EEPROM，不擅自启动开发服务；测试用 fake IO。
- 保存标准姿态保持原输出；刷新、Enter 和恢复状态都不自动进入跟随或重新居中。
- 主控完成配置仍不保存舵机编码器标定；未完成检查点可暂存草稿，完成后删除。
- 兼容代码写 //Compatible；命名超过三个属性的 props；不用组件专属全局 CSS。
- 保留型号、版本、诊断 revision=1、时效和错误位保护；未知固件不接受。

## Review Focus
- 检查点与实际驱动/型号/固件/模式不符时拒绝恢复；损坏文件不当作初始化完成。
- 断电/保存失败后保留恢复记录，Enter 先恢复硬件，再按已保存阶段恢复 RAM；不自动使能。
- 单次直立无法推安装偏航；首次至少直立/前倾，左倾做方向交叉验证。
- 早到的空快照不得把页面恢复锁定到第一步；串口探测不重写配置。
- ReferencePrepare 只能由明确开始按钮触发；未知/未准备坐标不能开启保持/跟随。

### Task 1: IMU 固件兼容
- [x] 用已抓包数据复现 1.1 身份拒绝；普通总线和调试共用身份校验。
- [x] 只接受 1.0/1.1；保留所有采样保护，错误显示实测身份；运行驱动测试。

### Task 2: IMU 姿态标定
- [x] 纯数学模块测三种姿态推安装四元数，覆盖 24 正交方向、噪声、错误倾斜和非有限输入。
- [x] robotd 按稳定窗口采集姿态，持久保存样本；第三次自动计算/保存；旧水平/高级入口保留。
- [x] 网页显示整只鸭子的姿态图例、逐次校准与成功状态；不默认要求四元数。

### Task 3: 持久进度与明确开始
- [x] 写前日志和检查点分开；每步已确认内容原子保存。
- [x] 重启后呈现已保存进度，恢复硬件坐标只在显式调试/开始请求下执行；最终清理检查点。
- [x] 退出调试保留已保存检查点；串口只读验证后恢复首个未完成步骤。
- [x] 零位步骤 Start 才 Prepare+Follow；恢复/下一步不隐式发运动操作。

### Task 4: 集成验证
- [x] Rust、前端、fake IPC E2E、ARM64 构建与独立审查；同步 API、版本、机制文档，提交未合并 PR。
