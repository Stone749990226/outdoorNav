# 部署和使用

在山猫 `~/outdoorNav-workspace` 执行。`python3 scripts/prepare.py` 只克隆缺失的主仓和 Client，不修改已有仓库。保留现场私有配置、地图、标注、校准和回退树，不能把旧进程状态复制到新部署。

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
cd ~/outdoorNav-workspace/robonix
export ROBONIX_SOURCE_PATH="$PWD"
export OUTDOOR_DEPLOY_ROOT="$PWD/robots/deep-robotics-lynx-s10/deploy/outdoor"
cargo build --locked --bin rbnx --bin robonix-codegen --bin robonix-soma --bin robonix-atlas --bin robonix-executor --bin robonix-pilot --bin robonix-liaison
cd "$OUTDOOR_DEPLOY_ROOT"
mkdir -p bin run
for f in rbnx robonix-{codegen,soma,atlas,executor,pilot,liaison}; do
  if [[ ! -e bin/$f && ! -L bin/$f ]]; then ln -s "$ROBONIX_SOURCE_PATH/target/debug/$f" "bin/$f"; fi
done
if [[ ! -e run/scene.port ]]; then echo 50120 > run/scene.port; fi
if [[ ! -d .venv ]]; then uv venv --system-site-packages --python /usr/bin/python3 .venv; fi
uv pip install --python .venv/bin/python -e "$ROBONIX_SOURCE_PATH/pylib/robonix-api" -r requirements.txt
source scripts/environment.sh
rbnx setup "$ROBONIX_SOURCE_PATH"
rbnx build -f robonix_manifest.yaml --no-update-check
ROBONIX_GATEWAY_PYTHON=/usr/bin/python3 rbnx build -p "$ROBONIX_SOURCE_PATH/services/client_gateway" --no-update-check
(cd "$ROBONIX_SOURCE_PATH/../robonix-client" && uv sync --frozen --python 3.12 --no-dev)
```

主仓需要 `capabilities/lib` 下三个接口子模块。Client 对话另需权限 600 的 `config/secrets.json.pilot`（UPSTREAM、MODEL、API_KEY），不要提交或输出。底盘 `robot_ip` 由清单明确指定。

填写 `config/gnss.base.yaml` 的 NTRIP 地址、用户和挂载点。密码放在
`config/secrets.json`，格式为 `{"NTRIP_PASSWORD":"实际密码"}`，权限设为 600。
这两个文件不提交。设备串口、IMU 安装方向、磁偏角、天线偏移均须现场核对。
航向参数已固化（2026-11-13）：`yaw_std_deg=20`、`max_yaw_2sigma_deg=45`，
取自 2026-11-11 现场授权（磁航向实测误差约 18°，20° 为假设不确定度）。
不再有逐次航向精度确认门槛：RTK 固定解且连续静止 5 秒后定位自动初始化。
安装旋转、磁偏角等现场核对项确认一次后随清单持久保存，无需重复配置。

## 启动和停止

按[快速启动](OUTDOOR_QUICKSTART.md)分终端启动和停止。服务 ACTIVE 不等于可以运动。

## 网页和操作顺序

在电脑转发网页端口：

```bash
LOCAL_PORT=18080
SCENE_PORT=50120  # 以 run/scene.port 为准
ssh -p 6003 -N -o ExitOnForwardFailure=yes \
  -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${SCENE_PORT}" nvidia@svr.gddg08.top
```

打开 `http://127.0.0.1:18080/outdoor`。修改 `LOCAL_PORT` 时，浏览器地址也要相应修改。

1. 首次使用时用遥控录制道路，检查楼梯区段并保存地图；后续启动自动加载最近保存的实采地图。
2. 核对地图向东/向北、实际位置和机头方向。定位需要有效 RTK 和连续静止 5 秒。
3. 在网页“详细信息 → 底盘控制”中手动应用导航模式、平地步态，并点击站起按钮，核对状态反馈。
4. 预览短平地路线，再执行；确认取消和到点停车后，最后验证楼梯。

到点容差取清单中的 fixed_arrival_m 和 float_arrival_m。楼梯步态期间暂停局部避障，保留急停和定位/反馈保护；
平地恢复避障。不要把目标放在楼梯边缘，也不要把楼梯与绕障叠加作为首次测试。

## 数据和排查

地图与原始采集在 `data/outdoor_mapping`，服务日志在 `run`，Robonix 进程日志和
状态在 `rbnx-boot`。导航执行期记录在 `run/navigation/records/`，
用 `robonix/services/navigation_outdoor/scripts/summarize_record.py` 复盘，详见服务仓库的 `docs/RECORDING.md`。Scene 标注在工作区的 `robonix/system/scene/rbnx-build/data`。
更新和清理构建前保留这些数据。

只看状态可读取 `http://127.0.0.1:19980/status`（定位）、
`http://127.0.0.1:19985/api/status`（导航），或查看 `/outdoor/chassis_status`。
使用 `bash scripts/stop_navigation.sh`，不要按通用 ROS/Python 进程名批量杀进程。

旧目录的数据和私密配置不自动搬运。首次迁移时在停止旧部署后，把需要的地图、
原始记录、Scene 标注和私密配置复制到上述新位置，再核对权限；旧部署仅作回退。
