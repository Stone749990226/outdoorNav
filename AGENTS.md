# 开发目标
山猫是一个轮足式机器人，现在需要使用RTK、十轴IMU的传感器工具，在山猫上适配室外导航功能
# 山猫常用命令
- 停止目前的服务
```sh
cd /home/nvidia/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
source scripts/environment.sh
bash scripts/stop_navigation.sh
```
- 开发与版本管理（2026-12-03 起）
直接在山猫 `/home/nvidia/outdoorNav-workspace/` 修改、测试和增量编译。
根目录及各组件是独立 Git 仓库；进入实际改动所属仓库先看 `git status`。
干净工作树可运行 `git pull --ff-only`；有本地改动时先检查并保留，不自动覆盖、硬重置或切错分支。
原语、服务和本体统一在 `robonix/`（主仓 dev 的开发分支）修改。Client 在 `robonix-client/`。旧组件仓库只作回退。
提交和 push 仍须用户明确授权；只提交本次修改，不包含运行记录、地图、密码和校准文件。
IMU 仓库已存在现场改动，不得当成可丢弃的差异。

不得为获得干净状态执行 `git reset --hard`、`git clean` 或删除 `.git`。

在确认服务已停止后，修改接口、清单或依赖需要在山猫构建：
```bash
cd /home/nvidia/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
source scripts/environment.sh
rbnx setup "$ROBONIX_SOURCE_PATH"
rbnx build -f robonix_manifest.yaml --no-update-check
```
只改 Python/网页时按改动决定是否需重启；运行检查须区分源码已改、进程已加载、实机已验证。
修改 Rust 工具需在 `robonix/` 编译，并更新部署 `outdoor/bin/`。

- 启动服务
```bash
cd /home/nvidia/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
bash scripts/start_navigation.sh
```
此命令加载环境并调用 `rbnx boot`，只启动服务和网页，不切换底盘模式、步态或站立状态。需要控制底盘时，在室外 Scene 的“详细信息 → 底盘控制”中手动选择（选择后立即切换）。
- 室外网页访问
室外地图以 robonix 服务运行在山猫上，启动后直接访问 `http://127.0.0.1:50120/outdoor`。第一次启动服务时告诉我这个访问地址。
# 回复风格
请你保持回答的简短和正确性，少用过于专业的术语。请你的回答面向小白用通俗的语言讲解。
bash脚本任务sleep的时间以及测试时间不要停留太长。尽可能高效完成任务。
在设计代码的时候优先保持演示的稳定性，如果有涉及停车的阈值需要配置，请与我确认。