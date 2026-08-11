#!/usr/bin/env bash
# 保存 rtabmap 3D SLAM 建图结果。
#
# 用法:
#   ./slam/save_map_3d.sh                 # 默认保存 lab 场景
#   ./slam/save_map_3d.sh --scene lab     # 保存到 maps/lab/
#   ./slam/save_map_3d.sh --scene warehouse  # 保存到 maps/warehouse/
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$HERE"

if [ ! -f /opt/ros/foxy/setup.bash ]; then
  echo "找不到 /opt/ros/foxy/setup.bash" >&2; exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash

# 解析 --scene 参数
SCENE="warehouse"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --scene) SCENE="$2"; shift 2 ;;
    *)       shift ;;
  esac
done

OUTDIR="$HERE/maps/$SCENE"
mkdir -p "$OUTDIR"

MAP_NAME="${SCENE}_map_3d"

echo "=== 保存 3D SLAM 地图到 $OUTDIR (场景: $SCENE) ==="

# 1. 触发 rtabmap 发布完整地图
echo "[1/3] 请求 rtabmap 发布完整地图 ..."
ros2 service call /publish_map \
  rtabmap_msgs/srv/PublishMap \
  "{global_map: true, optimized: true, graph_only: false}" \
  2>/dev/null || echo "  (publish_map 服务不可用，跳过)"

sleep 2

# 2. 保存 2D 栅格地图（nav2 格式）
echo "[2/3] 保存 2D 投影栅格 ..."
ros2 run nav2_map_server map_saver_cli \
  -f "$OUTDIR/$MAP_NAME" \
  --ros-args -p use_sim_time:=true \
  2>/dev/null && echo "  已保存 $OUTDIR/$MAP_NAME.pgm + .yaml" \
  || echo "  (map_saver 失败，可能 /map 尚未发布)"

# 3. 复制 rtabmap 数据库
echo "[3/3] 复制 rtabmap 数据库 ..."
if [ -f "$HOME/.ros/rtabmap.db" ]; then
  cp "$HOME/.ros/rtabmap.db" "$OUTDIR/rtabmap.db"
  echo "  已保存 $OUTDIR/rtabmap.db"
else
  echo "  未找到 ~/.ros/rtabmap.db"
fi

echo ""
echo "=== 完成 ==="
echo "后续路径规划用法："
echo "  2D 栅格(nav2): $OUTDIR/$MAP_NAME.yaml"
echo "  3D 点云(自定义): $OUTDIR/rtabmap.db"
