#!/bin/bash

OP_DIR=$(dirname "$(readlink -f "$0")")
export DATA_ROOT="$OP_DIR/data"
export PARAMS_ROOT="$DATA_ROOT/params"
export LOG_ROOT="$DATA_ROOT/comma"

# 比亚迪雷达，仅比亚迪MPC控制器
# export BYD_RADAR=1

# 配置说明：未指定配置则使用默认参数
# 启用配置替代：设置1，替代配置文件，仅用于测试，测试完成后请设置为0，否则会导致参数一直被覆盖
export ENABLE_CONFIG_OVERRIDE=1
export CONFIG_FILE="optimized" # 优化版参数
# export CONFIG_FILE="optimized1" #优化版参数
# export CONFIG_FILE="default" # v9默认参数
# export CONFIG_FILE="v9" # v9参数

# PLATFORM_HANTANG_DMEV (汉系列：DM、EV 及所有 DMi)
# export FINGERPRINT="BYD_HAN_DM_20"
# export FINGERPRINT="BYD_HAN_EV_20"
# export FINGERPRINT="BYD_TANG_DM"
# export FINGERPRINT="BYD_HAN_DMI_21"
# export FINGERPRINT="BYD_HAN_DMI_22"
# export FINGERPRINT="BYD_HAN_DMI_23"
# export FINGERPRINT="BYD_HAN_DMI_24"
# export FINGERPRINT="BYD_HAN_DMI_25"

# PLATFORM_TANG_DMI (唐 DMi 全系)
# export FINGERPRINT="BYD_TANG_DMI_21"
# export FINGERPRINT="BYD_TANG_DMI_22"
export FINGERPRINT="BYD_TANG_DMI_23"
# export FINGERPRINT="BYD_TANG_DMI_24"
# export FINGERPRINT="BYD_TANG_DMI_25"

# PLATFORM_SONG_PLUS_DMI (宋 Plus DMi + 宋 Pro DMi 全系)
# export FINGERPRINT="BYD_SONG_PLUS_DMI_21"
# export FINGERPRINT="BYD_SONG_PLUS_DMI_22"
# export FINGERPRINT="BYD_SONG_PLUS_DMI_23"
# export FINGERPRINT="BYD_SONG_PLUS_DMI_24"
# export FINGERPRINT="BYD_SONG_PLUS_DMI_25"
# export FINGERPRINT="BYD_SONG_PRO_DMI_21"
# export FINGERPRINT="BYD_SONG_PRO_DMI_22"
# export FINGERPRINT="BYD_SONG_PRO_DMI_23"
# export FINGERPRINT="BYD_SONG_PRO_DMI_24"
# export FINGERPRINT="BYD_SONG_PRO_DMI_25"

# PLATFORM_QIN_PLUS_DMI (秦 Plus DMi 全系)
# export FINGERPRINT="BYD_QIN_PLUS_DMI_21"
# export FINGERPRINT="BYD_QIN_PLUS_DMI_22"
# export FINGERPRINT="BYD_QIN_PLUS_DMI_23"
# export FINGERPRINT="BYD_QIN_PLUS_DMI_24"
# export FINGERPRINT="BYD_QIN_PLUS_DMI_25"

# PLATFORM_YUAN_PLUS_DMI_ATTO3 (元 Plus DMi / Atto3 全系)
# export FINGERPRINT="BYD_YUAN_PLUS_DMI_21"
# export FINGERPRINT="BYD_YUAN_PLUS_DMI_22"
# export FINGERPRINT="BYD_YUAN_PLUS_DMI_23"
# export FINGERPRINT="BYD_YUAN_PLUS_DMI_24"
# export FINGERPRINT="BYD_YUAN_PLUS_DMI_25"

# export FINGERPRINT="TOYOTA_COROLLA"
# export FINGERPRINT="TOYOTA_COROLLA_TSS2"


# 配置外部陀螺仪
# 设置IMU_ENABLED值：0：不启用外部陀螺仪，1：启用外部JY62陀螺仪，2：启用外部LSM6DS3陀螺仪
export IMU_ENABLED=2
export IMU_UART_PATH="/dev/jy62"           # JY62串口（IMU_ENABLED=1时使用）
export IMU_CH347_PATH="/dev/ch34x_pis_lsm6ds3"  # CH347设备（IMU_ENABLED=2时使用）

# 其他可选诊断开关（按需取消注释）
# export IMU_DIAG_EVERY_SECOND=1  # 每秒输出一次IMU诊断日志
# export SHOW_LEAD_STARTED_TEST=1 # 显示前车已起步的hud提醒

# 摄像头模式：普通模式和Campath 模式二选一
# 普通模式
# export ROAD_CAM=0
# export WIDE_CAM=2

# 相机路径模式
# 启用 by-path 模式
export USE_CAMPATH=1
# 设置具体的 by-path 设备（必须，否则脚本会提醒）
# 请根据实际 ls -l /dev/v4l/by-path/ 输出替换，以下仅示例
# 长焦，主摄像头，道路摄像头
export ROAD_CAM="/dev/v4l/by-path/pci-0000:67:00.4-usb-0:1:1.0-video-index0"
# # # 广角摄像头
export WIDE_CAM="/dev/v4l/by-path/pci-0000:65:00.3-usb-0:1:1.0-video-index0"


# 1920*1080p 参考
# imx678焦距：长焦：2000；广角：425；建议使用webcam_mmx
# hf500焦距：长焦3636；广角：772；待测试

# 需要手动调整的文件
# common/transformations/camera.py
# selfdrive/ui/ui.h # 修改后需要重新编译：tools/op.sh build

# 相机方案，按需启用一个即可
# 除678专用，其它相机都是1920*1080p 20fps
# ln -sfn "$OP_DIR/tools/webcam_678-4k专用" "$OP_DIR/tools/webcam"
ln -sfn "$OP_DIR/tools/webcam_mmx" "$OP_DIR/tools/webcam"
# ln -sfn "$OP_DIR/tools/webcam_v8_原版" "$OP_DIR/tools/webcam"
# ln -sfn "$OP_DIR/tools/webcam_v9_原版" "$OP_DIR/tools/webcam" # 实测用不了
# ln -sfn "$OP_DIR/tools/webcam_v9_优化版" "$OP_DIR/tools/webcam"


# ---------- 执行系统初始化（同一 Shell 环境）----------
source "$OP_DIR/helper/pre_setup.sh" || { echo "pre_setup.sh 执行失败"; exit 1; }

# 删除lsm6ds3_imu_offsets.txt后，每次启动OP都归零陀螺仪，注意：需要10-20秒进行校准，如果车一启动就开走，陀螺仪的数据是不对的
# rm -rf data/lsm6ds3_imu_offsets.txt

# ---------- 启动主程序 ----------
cd "$OP_DIR" &&
source .venv/bin/activate &&
USE_WEBCAM=1 NO_DM=1 system/manager/manager.py
