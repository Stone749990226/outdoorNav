# 部署和使用

以下在山猫上执行。源码和运行目录都在 `/home/nvidia/outdoorNav-workspace/`，部署位置为
`/home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor`。
本地工作区的同名服务目录用于开发；首次获取子仓库源码使用
`scripts/prepare.py`（配置见工作区 `tools/sources.json`，按分支跟随），现场部署统一同步本地当前源码。

## 同步到山猫

本地当前源码（含未提交修改）统一通过以下命令同步。先在山猫用 `rbnx shutdown`
停止正在运行的清单，再在电脑执行：

```bash
bash tools/sync_robot.sh --scene-port 50120
```

唯一正式目录为 `/home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor`，
就是完整源码镜像 `/home/nvidia/outdoorNav-workspace/` 里的同一份代码，不再有两份拷贝。
同步覆盖部署、服务、框架与三个山猫原语，保留地图、Scene 标注、日志、虚拟环境
和私密配置（`secrets.json`、`gnss.base.yaml`、`ground.local.json`、`preview-soul.md`、`*.bak-*`）。
同步后脚本会在山猫执行增量构建，不自动启动服务。省略 `--scene-port` 时沿用上次端口，首次为 `50108`。
源码只同步到工作区根目录，旧 `outdoor/packages/`、`outdoor/framework/` 在迁移 Scene 标注后删除。
简明步骤见[快速启动](OUTDOOR_QUICKSTART.md)。之后在山猫重新加载环境，再使用下面的启动命令。
`prepare.py` 按工作区 `tools/sources.json` 把各子仓库更新到分支最新（不钉 commit），会覆盖未提交修改；开发中的修改请在同步到山猫之后再运行。
旧 `./outdoor` 和 `robot_outdoor/cli.py` 已移除。

## 现场路线预览

实现与模块分工见[室外语义地点路线预览](OUTDOOR_PLACE_PREVIEW.md)。

当前清单会启动传感器、底盘和导航执行服务，未提供独立的只规划启动模式。
旧的 `OUTDOOR_MODE=preview` 开关已移除。网页路线预览和地图查看步骤见
[快速启动](OUTDOOR_QUICKSTART.md)。

## 首次准备

需要 ROS 2 Humble、drdds 消息、RoboSense SDK、Nav2（含 regulated pure pursuit）、
Robonix CLI/codegen 和 uv。工作空间路径可用 `ROS_SETUP`、`DRDDS_SETUP`、
`RSLIDAR_WS` 覆盖，默认分别是 `/opt/ros/humble/setup.bash`、
`$HOME/drdds_build_ws/install/setup.bash`、`$HOME/rslidar_ws`。

```bash
cd /home/nvidia/outdoorNav-workspace   # 主仓库根目录，拉取各子仓库分支最新
python3 scripts/prepare.py
cd /home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor
uv venv --system-site-packages --python /usr/bin/python3 .venv
uv pip install --python .venv/bin/python -e ../../robonix/pylib/robonix-api -r requirements.txt
```

`prepare.py` 只按分支拉取/更新各子仓库源码（不锁 commit，见部署目录的 `sources.json`），
不生成部署内 Robonix 配置和 GNSS 配置模板。Robonix CLI 与 codegen 应来自同一
锁定框架版本；安装方法见该框架 README。

填写 `config/gnss.base.yaml` 的 NTRIP 地址、用户和挂载点。密码放在
`config/secrets.json`，格式为 `{"NTRIP_PASSWORD":"实际密码"}`，权限设为 600。
这两个文件不提交。设备串口、IMU 安装方向、磁偏角、天线偏移均须现场核对。
航向参数已固化（2026-11-13）：`yaw_std_deg=20`、`max_yaw_2sigma_deg=45`，
取自 2026-11-11 现场授权（磁航向实测误差约 18°，20° 为假设不确定度）。
不再有逐次航向精度确认门槛：RTK 固定解且连续静止 5 秒后定位自动初始化。
安装旋转、磁偏角等现场核对项确认一次后随清单持久保存，无需重复配置。

## 构建、启动和停止

每个终端先加载环境。同步脚本已完成构建；直接在山猫修改代码时，才需要手动执行 `rbnx build -f robonix_manifest.yaml --no-update-check`。

```bash
bash scripts/start_navigation.sh
```

在另一个终端，进入同一目录并加载环境后：

```bash
rbnx caps -v
rbnx shutdown -f robonix_manifest.yaml
```

服务 ACTIVE 表示生命周期启动成功，位置和底盘是否允许导航要看 Scene 的状态。
`flock` 是系统文件锁，避免重复启动覆盖 Robonix 的进程记录。保持前台运行；
Ctrl-C 也会走 Robonix 的退出流程。不再有第二份 PID 文件。

室外导航和室内导航不要同时运行。启动脚本不控制底盘，Scene 默认加载最新保存的实采地图；启动 5 秒后输出未就绪原因，不会自动下发导航目标。

## 网页和操作顺序

在电脑转发网页端口：

```bash
LOCAL_PORT=18080
SCENE_PORT=50120  # 与同步时指定的端口一致
ssh -p 6003 -N -o ExitOnForwardFailure=yes \
  -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${SCENE_PORT}" nvidia@svr.gddg08.top
```

打开 `http://127.0.0.1:18080/outdoor`。修改 `LOCAL_PORT` 时，浏览器地址也要相应修改。

1. 首次使用时用遥控录制道路，检查楼梯区段并保存地图；后续启动自动加载最近保存的实采地图。
2. 核对地图向东/向北、实际位置和机头方向。定位需要有效 RTK 和连续静止 5 秒。
3. 在网页“详细信息 → 底盘控制”中手动应用导航模式、平地步态，并点击站起按钮，核对状态反馈。
4. 预览短平地路线，再执行；确认取消和到点停车后，最后验证楼梯。

到点容差为 3 米。楼梯及前后 1 米缓冲区暂停局部避障，保留急停和定位/反馈保护；
平地恢复避障。不要把目标放在楼梯边缘，也不要把楼梯与绕障叠加作为首次测试。

## 数据和排查

地图与原始采集在 `data/outdoor_mapping`，服务日志在 `run`，Robonix 进程日志和
状态在 `rbnx-boot`。导航执行期记录在 `run/navigation/records/`，
用 `scripts/summarize_record.py` 复盘，详见服务仓库的 `docs/RECORDING.md`。Scene 标注在工作区的 `robonix/system/scene/rbnx-build/data`。
更新和清理构建前保留这些数据。

只看状态可读取 `http://127.0.0.1:19980/status`（定位）、
`http://127.0.0.1:19985/api/status`（导航），或查看 `/outdoor/chassis_status`。
使用 `rbnx shutdown`，不要按通用 ROS/Python 进程名批量杀进程。

旧目录的数据和私密配置不自动搬运。首次迁移时在停止旧部署后，把需要的地图、
原始记录、Scene 标注和私密配置复制到上述新位置，再核对权限；旧入口已删除。
