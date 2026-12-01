# 开发目标
山猫是一个轮足式机器人，现在需要使用RTK、十轴IMU的传感器工具，在山猫上适配室外导航功能
# 山猫常用命令
- 连接山猫：ssh -p 6003 nvidia@svr.gddg08.top 
- 停止目前的服务
```sh
cd /home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor
source scripts/environment.sh
rbnx shutdown -f robonix_manifest.yaml
```
- 同步代码并增量编译
本地终端执行：
```bash
cd /home/stone/learn/outdoorNav
bash tools/sync_robot.sh --scene-port 50120
```
如果改动了本地代码，只需要同步一次并且做增量编译。

- 启动服务
```bash
cd /home/nvidia/outdoorNav-workspace/robot-deep_robotics-lynx_s10/outdoor
bash scripts/start_navigation.sh
```
此命令加载环境并调用 `rbnx boot`，只启动服务和网页，不切换底盘模式、步态或站立状态。需要控制底盘时，在室外 Scene 的“详细信息 → 底盘控制”中手动选择（选择后立即切换）。
- 室外地图端口转发
室外地图以robonix的服务运行在山猫上，如果本地想要访问该网站需要配置一次端口转发。另开本地终端：
```bash
LOCAL_PORT=18080
SCENE_PORT=50120
ssh -p 6003 -N -o ExitOnForwardFailure=yes \
  -L "127.0.0.1:${LOCAL_PORT}:127.0.0.1:${SCENE_PORT}" nvidia@svr.gddg08.top
```
当我让你第一次启动服务时，告诉我室外web端的访问地址为`http://127.0.0.1:18080/outdoor`
# 回复风格
请你保持回答的简短和正确性，少用过于专业的术语。请你的回答面向小白用通俗的语言讲解。
bash脚本任务sleep的时间以及测试时间不要停留太长。尽可能高效完成任务。
如果本地发生修改，部署到山猫的时候无需备份原有导航技术栈，而是直接替换
在设计代码的时候优先保持演示的稳定性，如果有涉及停车的阈值需要配置，请与我确认。