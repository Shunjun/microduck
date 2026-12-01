# 飞特舵机调试记录

在设备上运行，依赖 Python 3.9+ 与 `strace`：

```bash
sudo python3 scripts/record-feetech.py --port /dev/ttyS0 --rate 20 --duration 300
```

脚本旁路观察 **robotd 实际进行的串口收发**，不打开串口，不写寄存器，不停止、启动或重启服务。
robotd 应已运行；如果尚未运行，会等待最多120秒。看到 `READY` 后再操作网页。
Ctrl+C 停止记录并解除跟踪，robotd 继续运行。

日志默认位于 `/tmp/microduck-trace-日期-时间/`，用 `--out 路径` 指定新目录：

- `events.jsonl.gz`：每条实际写指令和回包，含时间、ID、地址、原始字节及解码值。观察到的发送不表示写入已成功。
- `snapshots.jsonl.gz`：默认每秒20帧，包含全部15个舵机。`observed` 是成功回包读到的值；`commanded` 是主机已发送的值，二者分别保留。
- `serial.strace`：原始收发证据，未修改字节或折回角度。
- `metadata.json` 与 `strace-stderr.txt`：进程、串口、记录参数及跟踪错误。

位置字段：`position56`（当前位置）、`goal42`（目标位置）、`goal67`（目标反馈）、
`offset31`、`min9`、`max11`、`mode33`。还会记录扭矩开关、输出上限、P/D寄存器、速度、负载、电流与故障。
**只有 robotd 实际读取或写入的寄存器才有对应值**；例如当前 robotd 不回读42号寄存器，
其 `goal42` 通常只出现在 `commanded`，不能据此宣称舵机已接受该目标。
56号起的15字节反馈已包含67号目标反馈。

`encoder_degrees = position56 × 360 / 4096` 是未折回的编码器角度，**不是标定后的关节角**。
`age_ms` 是各读数的年龄；20Hz只是记录频率，无法让原本更慢的总线产生20Hz新读数。
`late_ms` 和退出时的实际帧率反映记录器自身的调度情况。通信故障时保留上次成功值、年龄与错误回包，
不会把错误回包当成新的有效位置。`strace` 会增加系统调用延迟，因此也应保留其原始时间。

记录期间不要重启 robotd、切换串口或开启另一个串口调试器。robotd 退出时记录器退出，
避免把新进程误当作同一段记录。此工具不主动改变运动、限位、偏移或保护逻辑。

本地验证协议解析：

```bash
python3 -B -m unittest discover -s scripts/tests -p test_record_feetech.py
```
