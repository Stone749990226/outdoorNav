# OutdoorNav：山猫室外导航联调

[新手入门：从录路到导航](docs/OUTDOOR_ROUTE_GUIDE.md) · [快速启动与 Client 对话](docs/OUTDOOR_QUICKSTART.md) · [部署](docs/DEPLOYMENT.md) · [隔离仿真](simulation/README.md) · [现场复验](docs/VALIDATION.md)

本仓维护仿真、现场工具、验证记录和历史场景。业务代码只在 `syswonder/robonix` 的 `dev` 基线上开发，Client 单独安装在 `robonix-client`。`robonix` 是主仓在本工作区的目录名，不是另一个上游仓库。

| 主仓相对路径 | 用途 |
|---|---|
| `robots/deep-robotics-lynx-s10/deploy/outdoor` | 室外清单、配置和启动脚本，不用本体根清单 |
| `robots/deep-robotics-lynx-s10/primitives/lidar` | Airy 点云，不使用 N10P |
| `primitives/chassis/deep_robotics_lynx_s10/ros2` | 底盘、反馈和步态保护 |
| `primitives/gnss/g70`、`primitives/imu/wit`、`primitives/camera/rtsp` | 传感器 |
| `services/localization_outdoor`、`services/mapping_outdoor`、`services/navigation_outdoor` | 定位、路网和导航 |
| `system/scene`、`services/client_gateway` | 网页和 Client 接入 |

首次执行 `python3 scripts/prepare.py --dry-run` 预览，再去掉 `--dry-run` 只克隆缺少的仓库。已有仓库只显示状态，不切分支、不重置。更新前分别检查分支、现场修改和运行状态，记录实际提交。旧工作区的 `robonix` 仍保存 Git 工作树元数据和回退部署，不可直接删除。
