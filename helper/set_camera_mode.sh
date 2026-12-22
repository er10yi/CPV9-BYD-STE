#!/bin/bash

# -------------------- 1. 摄像头设备配置 --------------------
# 支持两种模式：
#   - 普通模式（USE_CAMPATH 未设置或为 0）：使用 /dev/videoX 索引
#   - Campath 模式（USE_CAMPATH=1）：使用 /dev/v4l/by-path/ 下的 persistent 名称
#
# 不提供默认值，不强制检查，直接透传用户已设置的变量（未设置则保持空）

if [ "${USE_CAMPATH:-0}" = "1" ]; then
    echo "📷 Campath 模式已启用，请确保已设置需要的 by-path 设备变量。"
else
    echo "📷 普通模式（使用 /dev/video 索引）"
fi

# 导出设备变量（如果已定义则导出，否则导出空值）
export ROAD_CAM="${ROAD_CAM}"
export DRIVER_CAM="${DRIVER_CAM}"
export WIDE_CAM="${WIDE_CAM}"


# -------------------- 输出当前配置 --------------------
echo "📹 设备配置:"
echo "   ROAD_CAM   = ${ROAD_CAM:-(未设置)}"
echo "   DRIVER_CAM = ${DRIVER_CAM:-(未设置)}"
echo "   WIDE_CAM   = ${WIDE_CAM:-(未设置)}"
if [ "${USE_CAMPATH:-0}" = "1" ]; then
    echo "🔗 Campath 模式已启用（使用 by-path 设备）"
else
    echo "🔗 普通模式（使用 /dev/video 索引）"
fi