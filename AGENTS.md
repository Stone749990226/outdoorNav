# 山猫室外导航

通过 `ssh -p 6003 nvidia@svr.gddg08.top` 连接山猫，在 `~/outdoorNav-workspace` 开发。

```bash
cd ~/outdoorNav-workspace/robonix/robots/deep-robotics-lynx-s10/deploy/outdoor
source scripts/environment.sh
```

- 启动导航：`bash scripts/start_navigation.sh`
- 停止导航：`bash scripts/stop_navigation.sh`

修改接口、清单或依赖后，停止服务并重新构建：

```bash
rbnx setup "$ROBONIX_SOURCE_PATH"
rbnx build -f robonix_manifest.yaml --no-update-check
```
