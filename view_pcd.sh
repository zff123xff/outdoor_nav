#!/usr/bin/env bash
# Launch the standalone interactive PCD viewer (no ROS or RViz required).
set -euo pipefail

if [[ $# -eq 0 || "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    echo "用法: bash view_pcd.sh /路径/地图.pcd [--z-min 高度] [--z-max 高度]"
    echo "也可传入包含 optimized_map.pcd 的目录。"
    echo "在界面拖动 Z 高度滑块裁切；鼠标左键拖动点云可旋转。"
    echo "裁切结果可从界面另存为新的 PCD 文件。"
    exit 0
fi

viewer_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$viewer_root/scripts/view_pcd_gui.py" "$@"
