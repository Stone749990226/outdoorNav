# 室外地点与对话

在 Scene 加载实采地图，标记并保存地点。按[快速启动](OUTDOOR_QUICKSTART.md)打开 Client，先只读查询地点，核对地图和名称。Scene 的 `list_outdoor_targets`、`resolve_outdoor_target` 负责查询和解析，导航服务 `follow_reference` 执行路线。查询、预览与执行是不同操作，导航请求被接受也不代表到达。

检查标注是否属于当前地图，存在同名目标时先澄清。切换地图后重新查询。仿真使用独立 mock-demo 和脚本模型，不证明真实模型或真机可用。
