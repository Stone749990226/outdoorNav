# 室外导航快速启动

山猫 RTK＋WIT IMU 室外导航的最短操作路径。细节和排错见
[DEPLOYMENT.md](DEPLOYMENT.md)、[VALIDATION.md](VALIDATION.md) 和
[ARCHITECTURE.md](ARCHITECTURE.md)。

## 1. 更新和修改代码（山猫上）

```bash
cd /home/nvidia/outdoorNav-workspace
git status
# 仅工作树干净且需要更新时执行：
git pull --ff-only
```

组件是独立仓库，进入对应目录分别检查/更新；根仓库的 pull 不会更新所有组件。
优先直接在山猫编辑和测试。不要运行旧 `tools/sync_robot.sh` 或会硬重置的 `scripts/prepare.py`。

确认服务停止后，接口/清单/依赖改动可增量构建：

```bash
cd /home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor
source scripts/environment.sh
rbnx build -f robonix_manifest.yaml --no-update-check
```

网页端口仍读取 `outdoor/run/scene.port`，当前为 50120，不需要迁移地图和日志。

## 2. 启动（山猫上）

```bash
cd /home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor
bash scripts/start_navigation.sh
```

前台运行，Ctrl+C 退出；另开终端需要停止时：

```bash
source scripts/environment.sh
rbnx shutdown -f robonix_manifest.yaml
```

启动只拉起服务和网页，不控制底盘；Scene 默认加载最近保存的实采地图，5 秒后报告未就绪原因。

## 3. 看页面

```bash
LOCAL_PORT=18080
SCENE_PORT=50120   # 山猫 outdoor/run/scene.port 里的值
ssh -p 6003 -N -o ExitOnForwardFailure=yes \
  -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${SCENE_PORT}" nvidia@svr.gddg08.top
```

打开 `http://127.0.0.1:18080/outdoor`。相机页 `/cam`，室外标签用 `?map_type=outdoor`。

## 4. 准备导航（有 RTK 固定解的室外空地）

1. 等待定位固定：页面显示 RTK 固定解，且连续静止约 5 秒。
2. 在“详细信息 → 底盘控制”里应用**导航模式**、**平地步态 12290**，然后站起；核对状态反馈。
   也可以在已站稳时执行 `python3 tools/navigation/prepare_navigation.py --apply`（不发速度、不自动站起）。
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
