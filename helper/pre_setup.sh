#!/bin/bash
# 此脚本被 start.sh source 调用，所有变量由外部提供（OP_DIR, IMU_ENABLED 等）

# 确保 OP_DIR 已定义
if [ -z "$OP_DIR" ]; then
    echo "错误：OP_DIR 未定义，请由 start.sh 调用" >&2
    return 1 2>/dev/null || exit 1
fi

# 复制 IMU udev 规则
sudo cp "$OP_DIR/tools/13-imu-sensors.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo chmod -R 777 /dev/bus/usb/*

# 编译 CH347 驱动（若不存在）
KO_FILE="$OP_DIR/system/sensord/ch347_driver/ch34x_pis.ko"
if [ ! -f "$KO_FILE" ]; then
    echo "正在编译 ch347 驱动，请稍候..."
    cd "$OP_DIR/system/sensord/ch347_driver" || { echo "目录不存在" >&2; return 1 2>/dev/null || exit 1; }
    if make >/dev/null 2>&1; then
        echo "✅ 驱动编译成功"
    else
        echo "❌ 驱动编译失败，请检查依赖和内核头文件" >&2
        return 1 2>/dev/null || exit 1
    fi
    # 若旧模块已加载则卸载
    if lsmod | grep -q ch34x_pis; then
        sudo rmmod ch34x_pis 2>/dev/null && echo "旧模块已卸载"
    fi
else
    echo "ch347驱动已存在，无需编译"
fi

# 根据 IMU_ENABLED 进行设备配置
if [ "$IMU_ENABLED" = "1" ]; then
    # JY62 串口权限
    sudo chmod -R 666 /dev/ttyUSB* 2>/dev/null
    sudo chmod -R 666 /dev/jy62 2>/dev/null
elif [ "$IMU_ENABLED" = "2" ]; then
    # LSM6DS3 需要加载 CH347 模块
    echo "加载CH347驱动..."
    if ! lsmod | grep -q ch34x_pis; then
        sudo insmod "$KO_FILE" && echo "模块加载成功。"
        sleep 1
    else
        echo "模块 ch34x_pis 已加载"
    fi
    # 检查设备并授权
    if ls /dev/ch34x_pis* 1>/dev/null 2>&1; then
        echo "✅ ch347 设备已接入"
        sudo chmod -R 666 /dev/ch34x_pis*
    else
        echo "⚠️ ch347 未接入"
    fi
fi

# 所有初始化完成，返回
return 0 2>/dev/null || exit 0