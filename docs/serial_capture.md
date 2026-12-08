# PowerShell 串口采集

采集脚本只接收串口，DTR/RTS 关闭。当前固件用 230400、8N1。旧版固件用 115200，可移除 `-Baud 230400` 继续采集。

1. 烧录完成后，在 VOFA 中关闭串口连接，释放 COM9。
2. 在普通 PowerShell 终端执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File "D:\FOC_Projects\motor-control\tools\capture_serial.ps1" -Port COM9 -Baud 230400 -Seconds 120 -UntilAction
```

3. 等 `CAPTURE READY`，按 Reset，等终端显示板端的 `P1F1,READY_PRESS_PA12` 后，再按 PA12 启动原有实验。终端仅回显 FW1 版本和 P1F1 操作提示，全部数据仍保存到文件。
4. 独立 Q20 和 Q60 换向试验支持 `-UntilAction`。脚本在收到结束提示、通过 CRC 的结果头和连续的全部样点后自动保存。缺少 `FW1` 时会提示启动版本行丢失。其他模式、数据未收齐或者缺少结束提示时，等到两分钟或按 Q 结束。采集结束只关闭串口。用 VOFA 时选择 230400。使用 Python 串口工具连接当前固件时传入 `--baud 230400`。
5. 把终端打印的 `LOG=` 路径发给分析对话。以后统一默认保存到 `D:\FOC_Projects\实验数据\本次时间目录\`，不覆盖上次数据。之前保存在 build 中的日志保留原位置。

`serial.log` 保存原始接收字节，可作为 ASCII 文本查看，没有添加主机时间戳、过滤行或改写换行，因此保留协议 CRC。`session.json` 记录主机配置、仓库 HEAD 和未提交状态；实际烧录版本仍以收到的 FW1 和配置帧为准。`capture-status.json` 记录采集结束方式和字节数；采集超时结束不代表实验成功，实验结论需要检查动作结果、CRC 和序号完整性。

文件边写边刷新。异常或 Ctrl+C 时保留已写入数据，末行可能不完整；没有数据时也保留空日志，不能当作实验通过。只覆盖串口打开后的数据，无法找回 VOFA 已覆盖的历史。采集期间不要用 VOFA 或其他工具再次打开 COM9。需要更久可把 `-Seconds 120` 改为 `300`。
