# 验证和现场复验

本轮只验证软件和隔离测试。实机启动、动态定位精度、真实运动与楼梯效果由操作员后续验收。

## 离线检查

在工作区根目录执行，先完成主仓构建：

```bash
source robonix/robots/deep-robotics-lynx-s10/deploy/outdoor/scripts/environment.sh
export ROS_DOMAIN_ID=176 ROS_LOCALHOST_ONLY=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
"$LYNX_PYTHON" -m pytest tools/tests simulation/tests
(cd "$OUTDOOR_DEPLOY_ROOT" && "$LYNX_PYTHON" -m pytest tests/)
(cd "$ROBONIX_SOURCE_PATH/primitives/chassis/deep_robotics_lynx_s10/ros2" && "$LYNX_PYTHON" -m pytest tests/)
```

底盘测试覆盖反馈过期、非法步态、指令超时和速度限制。
Scene 测试使用真实网页后端、地图逻辑和生成的 gRPC，控制端使用内存任务记录，不接硬件。
DDS 测试需要 ROS/drdds，仅在本机隔离 domain 229/230 通信，缺少依赖时跳过。

## 现场复验

1. 启动、停止，确认底盘原语只转发必要控制消息，不转发本体 `/ODOM` 或坐标变换。
2. 核对 RTK 数据、100 Hz IMU、雷达点云、实际步态和 usage_mode 反馈。
3. 录制、保存和重新加载新地图，确认原点、位置与航向一致。
4. 完成磁航向质量、安装方向和传感器偏移核对，再填写真实的确认参数。
5. 人工监督下执行短平地路线，检查取消、定位失效、控制指令中断和到点停车。
6. 最后验证楼梯切步态：先停稳、等待真实反馈、通过后恢复平地避障。

## 定位状态怎么读

RTK 解状态是接收机的固定/浮点/不可用；初始化阶段与解状态分别显示。
纯惯导时长只计算本次失锁段，恢复可用 RTK 后清零。距上次固定解从每条新接受的
固定解重新计时。页面关闭后 Scene 仍记录状态到 `run/scene_requests/localization.jsonl`。

持续输出位置不代表允许新任务，也不代表已经达到现场运动精度。静止初始化不能代替标定。
