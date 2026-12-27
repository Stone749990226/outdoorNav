# 室外导航模拟

在具备 ROS 2 Humble、Nav2 和已构建 Robonix 依赖的机器上运行。
只替换底层原语，使用真实定位、地图、导航和 Scene 服务；不连接真实串口、底盘或 `/ODOM`。
卫星位置由模拟器生成，室内不需要真实 RTK 信号。平地控制与山猫共用 `deploy/outdoor/config/outdoor_nav2.yaml`，需安装 Nav2 的 `nav2_rotation_shim_controller`。默认 ROS domain 176、Scene 50118，与实机 domain 0/80、Scene 50120 分开。

## 启动

先构建主仓部署，在 OutdoorNav 根目录执行 `bash simulation/start.sh --run-dir "$(mktemp -d)"`。默认从 `robonix` 加载主仓服务、Atlas 和部署虚拟环境；`SIM_DEPS_ROOT` 可指定另一份完整主仓。仿真不读取现场密钥。不要与正式 Client 共用端口。

在山猫上运行时，电脑转发两个模拟端口：

```bash
ssh -p 6003 -N -L 19890:127.0.0.1:19890 -L 50118:127.0.0.1:50118 nvidia@svr.gddg08.top
```

打开 `http://127.0.0.1:19890/`。黄色栏始终标识模拟模式，下面嵌入真实 Scene。
默认加载 `mock-demo` 地图，并提供“快递点”；在 Scene 中预览、执行和取消。
控制栏可以切换 FIXED/FLOAT、拔出 IMU、断开底盘反馈、停止步态响应、加入速度噪声。
Ctrl-C 停止本次模拟；重新启动后虚拟山猫回到配置起点。

`simulation/config/default.json` 配置起点（x 向东、y 向北，yaw 东为 0°、逆时针）、
端口、速度和到点容差。默认模拟到点容差为 0.5 米、滚动空场为 20×20 米，实机仍使用自己的现场配置。
机头沿 IMU 负 Y 轴，模拟数据精确采用该安装关系，不借用实机未验证的磁航向误差。

## 实测转向响应模型

`world.py` 默认加入从现场数据拟合的转向响应，配置在 `response` 中：

- `command_delay_s = 0.70`：DWB 指令到转发输出的链路延迟；
- `chassis_delay_s = 0.20`：底盘纯延迟；两者合计约 0.9 秒纯延迟；
- `first_order_tau_s = 0.20`、`gain = 0.9536`：随后的一阶角速度响应；
- 指令断流超过 `command_timeout_s = 0.35` 后，延迟队列清零并停车。

导航策略里的 `min_angular_speed_rps` 默认取现场值 **0.1 rad/s**，设置
`gait_switching_enabled`、`estimator_mode`、`course_heading`、`global_rolling` 也都可以在配置中覆盖。
`default.json` 保留 L 形平地加楼梯示例；`response` 默认就是上面这组现场拟合值。
`nav2_angular_deadband_rps` 默认取 **0.15 rad/s**：Nav2 经速度平滑后的角速度绝对值低于它时直接丢弃为 0，
步态切换点的 `align_to_heading` 命令不走这个 Nav2 死区过滤。

## 复现现场直线 S 弯

`config/field-s-curve.json` 是一条 10 米直线，用来复现现场直线段的周期摆动：

- 起点横向偏差 -0.09 米、航向偏差 -15°，来自现场起步条件；
- 平地、`estimator_mode=legacy`、`course_heading=true`，没有航向噪声或磁跳变；
- 0.9 秒纯延迟、0.2 秒一阶响应、0.1 rad/s 小转角下限；
- 30 米不滚动栅格，避免滚动代价地图在长任务中切换窗口干扰复现。

从工作区执行 `bash simulation/start.sh --config simulation/config/field-s-curve.json --run-dir "$(mktemp -d)"`。这是历史对照场景。

通过 Scene 执行到 `(10, 0)`，或用 `--map` 导入的实际地图执行。转向和横向指标用控制接口的
`/state` 真值核对，不能只看定位输出。该模型是二维运动学，不验证轮足抬腿动力学；
长时间任务还可能暴露真实导航动作的排队超时，先看短直线的摆动是否复现。

## 室内复验

在工作区根目录运行。两轮要串行，每次使用新目录。第一轮为默认融合定位，第二轮只把定位模式和航向来源切到山猫配置。两轮均使用虚拟底盘和模拟卫星数据，不读取实机串口或密码。

```bash
bash simulation/start.sh --smoke --run-dir "$(mktemp -d)"
```

```bash
run=$(mktemp -d)
python3 - "$run/rtk.json" <<'PY'
import json, sys
from pathlib import Path
cfg = json.loads(Path('simulation/config/default.json').read_text())
cfg.update(estimator_mode='rtk', course_heading=True)
Path(sys.argv[1]).write_text(json.dumps(cfg))
PY
bash simulation/start.sh --smoke --config "$run/rtk.json" --run-dir "$run"
```

以本轮 `smoke-result.json` 和进程退出码为准。到达快递点后，测试还会反向起步、行进中取消，再次起步后断开 IMU，检查模拟真速度是否在 4 秒内降到停车范围。测试会在断流后取消任务再恢复连接，确认旧任务不会重启。使用陀螺仪积分航向时，断流会使航向失效；测试会在确认模拟车停止并请求取消后，通过模拟栈的生命周期接口重新初始化定位，不绕过故障锁定。真实设备不会因此自动重启定位。

## 旧地图与检查

导入地图时，RTK 直定位使用天线参考点，融合定位使用车体参考点。旧地图缺少标识时按天线参考点处理；不匹配时需选用对应的定位模式，不能仅改标签。可附加 `--map` 指定旧地图副本，或 `--smoke` 验证到点、取消与断流。记录保存在本次 `--run-dir`。仿真只替换硬件，不验证实车磁干扰、轮足动力学和真实楼梯通过能力。
