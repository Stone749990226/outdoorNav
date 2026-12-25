# 室外导航快速启动

山猫 RTK＋WIT IMU 室外导航的最短操作路径。细节和排错见
[DEPLOYMENT.md](DEPLOYMENT.md)、[VALIDATION.md](VALIDATION.md) 和
[ARCHITECTURE.md](ARCHITECTURE.md)。

## 1. 导航服务（山猫终端一，前台）

首次请先按[部署说明](DEPLOYMENT.md)构建。不要同时启动旧栈。

```bash
cd ~/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
bash scripts/start_navigation.sh
```

## 2. 对话（山猫终端二，前台）

Scene 可访问后，再执行：

```bash
cd ~/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
python3 scripts/start_client.py --chat
```

先问“只列出当前室外地图的地点，不执行导航”。现场确认后才发送“导航到”加唯一地点名。停止时先取消任务并确认停车，退出 Client，再退出导航启动器。不要并行 shutdown。

## 3. 电脑端口转发（另开终端）

```bash
ssh -p 6003 -N -o ExitOnForwardFailure=yes -L 127.0.0.1:7860:127.0.0.1:7860 -L 127.0.0.1:50120:127.0.0.1:50120 nvidia@svr.gddg08.top
```

Client：http://127.0.0.1:7860/ ；Scene：http://127.0.0.1:50120/outdoor 。Scene 端口以部署目录 `run/scene.port` 为准。

## 4. 准备导航（有 RTK 固定解的室外空地）

1. 等待定位固定：页面显示 RTK 固定解，且连续静止约 5 秒。
2. 在“详细信息 → 底盘控制”里应用**导航模式**、**平地步态 12290**，然后站起；核对状态反馈。
3. 需要修正航向时用“航向校准”：设置距离（默认 10 m）和速度（0.4 m/s），确认后机器人直行，
   RTK 位移到点后停稳拟合，结果写入 `outdoor/run/localization/heading_calibration.json`。
4. 先跑短平地路线验证到点停车和取消，再上楼梯路线。

## 5. 复盘

每次执行都在 `outdoor/run/navigation/records/<时间>_<任务id前8位>/` 留一份：

| 文件 | 用途 |
|---|---|
| `meta.json` | 任务、目标、地图、参考路线长度、生效配置 |
| `result.json` | 结束状态与原因；缺失说明服务异常退出 |
| `events.jsonl` | 先看这个：规划/重规划、受阻、步态请求与等待、停车原因 |
| `state.jsonl` | 10 Hz 定位/航向/三段指令/底盘实际速度 |
| `imu.jsonl`、`scan.jsonl` | 原始 IMU 与 2D 扫描 |

取回：`scp -P 6003 -r nvidia@svr.gddg08.top:<记录目录> ./records/`（端口以现场转发为准）。
