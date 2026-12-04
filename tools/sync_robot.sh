#!/usr/bin/env bash
# 在本地执行：同步源码，然后在山猫上复用已有产物编译，不启动服务。
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
REMOTE="nvidia@svr.gddg08.top"
WORKSPACE="/home/nvidia/outdoorNav-workspace"
DEPLOY="$WORKSPACE/robot-deep_robotics-lynx_s10/outdoor"
SCENE_PORT=""
usage() {
  echo "用法：bash tools/sync_robot.sh [--scene-port 端口]"
  echo "直接正式同步并增量编译；省略端口时沿用山猫设置（首次为 50108）。"
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --scene-port)
      if [[ $# -lt 2 || ! "$2" =~ ^[0-9]{1,5}$ ]]; then
        usage >&2; exit 2
      fi
      SCENE_PORT=$((10#$2))
      if (( SCENE_PORT < 1 || SCENE_PORT > 65535 )); then
        echo 'Scene 端口范围为 1～65535。' >&2; exit 2
      fi
      shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
SSH=(ssh -p 6003 -o BatchMode=yes -o ConnectTimeout=8)
export RSYNC_RSH='ssh -p 6003 -o BatchMode=yes -o ConnectTimeout=8'
FLAGS=(-azc --delete
  --filter='R **/__pycache__/***' --filter='R **/*.pyc'
  --exclude=.git --exclude=.venv --exclude=__pycache__
  --exclude='*.pyc' --exclude='*.egg-info' --exclude=.pytest_cache
  --exclude=rbnx-build --exclude=rbnx-boot --exclude=target --exclude=node_modules
  --exclude=build --exclude=dist --exclude=run --exclude=logs --exclude=data
  --exclude=backups --exclude=.robonix
  --exclude='*.log' --exclude='*.jsonl' --exclude=recordings
  # 旧副本先排除，完成同步后迁移标注并删除；运行资源继续保留。
  --exclude=robot-deep_robotics-lynx_s10/outdoor/packages
  --exclude=robot-deep_robotics-lynx_s10/outdoor/framework
  --exclude=robot-deep_robotics-lynx_s10/outdoor/bin
  --exclude=robot-deep_robotics-lynx_s10/outdoor/models
  --exclude=primitive-orbbec-camera
  --exclude=secrets.json --exclude=gnss.base.yaml
  --exclude=ground.local.json --exclude=preview-soul.md --exclude='*.bak-*')
"${SSH[@]}" "$REMOTE" \
  "test ! -e '$WORKSPACE/.git' && mkdir -p '$DEPLOY/run' && flock -n '$DEPLOY/run/boot.lock' true" || {
    echo '同步已弃用：含 .git 的山猫工作区禁止覆盖，请直接 SSH 编辑山猫上的文件；其他部署请检查连接与启动锁。' >&2
    exit 1
  }

echo '同步工作区源码：'
rsync "${FLAGS[@]}" "$ROOT/" "$REMOTE:$WORKSPACE/"
# 普通同步保留 data；仅单独更新仓库自带的示例地图。
EXAMPLE_MAP=service-map-outdoor-rbnx/data/examples/example-campus/map.json
EXAMPLE_FLAGS=(-azc --relative)
rsync "${EXAMPLE_FLAGS[@]}" "$ROOT/./$EXAMPLE_MAP" "$REMOTE:$WORKSPACE/"
echo '在山猫上增量编译：'
# 路径固定，端口已限制为整数；不把任意用户文本拼入远程命令。
"${SSH[@]}" "$REMOTE" "bash -s -- '$DEPLOY' '$SCENE_PORT'" <<'REMOTE_BUILD'
set -euo pipefail
cd "$1"
exec 9>run/boot.lock
flock -n 9
# 清理旧源码副本前，保留旧 Scene 尚未迁移的标注数据。
if [[ -d framework/robonix/system/scene/rbnx-build/data ]]; then
  mkdir -p ../../robonix/system/scene/rbnx-build/data
  rsync -a --ignore-existing framework/robonix/system/scene/rbnx-build/data/ \
    ../../robonix/system/scene/rbnx-build/data/
fi
rm -rf -- packages framework
source scripts/environment.sh
if [[ -n "$2" ]]; then export SCENE_WEB_PORT="$2"; fi
SOURCE_HASH="$("$LYNX_PYTHON" ../../tools/robot_source_hash.py ../..)"
BUILT_HASH="$(cat run/built-source.sha256 2>/dev/null || true)"
if [[ "$SOURCE_HASH" != "$BUILT_HASH" ]] || [[ ! -x bin/rbnx || ! -x bin/robonix-codegen ]]; then
  # 工具与接口源码必须配套，Cargo 会复用 target 中的缓存。
  (
    cd "$ROBONIX_SOURCE_PATH"
    cargo build --locked -j 2 -p robonix-cli -p robonix-codegen -p robonix-atlas -p robonix-soma
  )
  mkdir -p bin
  for tool in rbnx robonix-codegen robonix-atlas robonix-soma; do
    install -m 755 "$ROBONIX_SOURCE_PATH/target/debug/$tool" "bin/$tool"
  done
  rbnx build -f robonix_manifest.yaml --no-update-check
  printf '%s\n' "$SOURCE_HASH" > run/built-source.sha256.tmp
  mv run/built-source.sha256.tmp run/built-source.sha256
else
  echo '源码内容未变化，跳过工具和服务编译。'
fi
printf '%s\n' "$SCENE_WEB_PORT" > run/scene.port.tmp
mv run/scene.port.tmp run/scene.port
echo "同步和编译完成，Scene 端口：$SCENE_WEB_PORT。服务尚未启动。"
REMOTE_BUILD
