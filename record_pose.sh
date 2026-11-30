#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "用法: $0 [-o 输出目录] Left|Right [F|L|R]" >&2
  echo "例如: $0 -o ~/data/aps_002 Left F" >&2
  echo "省略 F/L/R 时默认使用 F。" >&2
  exit 2
}

output_dir="$PWD"
while getopts ":o:h" opt; do
  case "$opt" in
    o) output_dir="$OPTARG" ;;
    h) usage ;;
    :) echo "选项 -$OPTARG 需要一个输出目录。" >&2; usage ;;
    \?) echo "未知选项: -$OPTARG" >&2; usage ;;
  esac
done
shift $((OPTIND - 1))

[[ $# -ge 1 && $# -le 2 ]] || usage
side_input="${1,,}"
pose_input="${2:-F}"
pose_input="${pose_input^^}"
case "$side_input" in
  left|right) ;;
  *) echo "side 必须是 Left 或 Right" >&2; exit 2 ;;
esac
case "$pose_input" in
  F|L|R) ;;
  *) echo "pose 必须是 F、L 或 R" >&2; exit 2 ;;
esac

if ! command -v ros2 >/dev/null 2>&1; then
  echo "找不到 ros2，请先执行: source /opt/ros/humble/setup.bash" >&2
  exit 1
fi

mkdir -p "$output_dir"
cd "$output_dir"

bag_name="front_${side_input}_top_${pose_input}"
echo "开始录制 ${bag_name}，保持 APS 和标定物静止 6 秒。"
if timeout --preserve-status --signal=INT 6s ros2 bag record -s sqlite3 -o "$bag_name" \
  /sensing/lidar/front/pointcloud_raw_ex \
  "/sensing/lidar/${side_input}/pointcloud_raw_ex" \
  /sensing/lidar/top/pointcloud_raw_ex /tf /tf_static; then
  status=0
else
  status=$?
fi

# timeout may return 124, 130 or 143 when it stops ros2 bag with SIGINT.
# These statuses mean the requested six-second capture ended normally.
if [[ $status -eq 0 || $status -eq 124 || $status -eq 130 || $status -eq 143 ]]; then
  echo "录制完成: ${bag_name}"
  exit 0
fi

echo "录制结束，退出码: ${status}，请检查终端输出和 bag 目录。" >&2
exit "$status"
