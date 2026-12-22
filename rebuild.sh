#!/bin/bash
set -euo pipefail

# -------------------- 网络检测函数 --------------------
check_network() {
    # 尝试 ping 公共 DNS（1.1.1.1）或访问国内稳定域名
    if sudo ping -c 1 -W 2 1.1.1.1 >/dev/null 2>&1; then
        return 0
    elif curl -s --connect-timeout 3 https://www.baidu.com >/dev/null 2>&1; then
        return 0
    else
        echo "❌ 网络不可达，请检查网络连接后再执行" >&2
        return 1
    fi
}

# 执行网络检查
echo "🔍 检查网络连接..."
if ! check_network; then
    exit 1
fi
echo "✅ 网络连接正常"

# 检查是否传入跳过确认的参数（-y 或 --yes）
if [[ $# -eq 0 ]] || [[ "$1" != "-y" && "$1" != "--yes" ]]; then
    echo ""
    echo "即将执行以下操作："
    echo "  - scons -c"
    echo "  - rm -rf .venv"
    echo "  - tools/op.sh setup"
    echo "  - tools/op.sh build"
    echo ""
    read -p "按 Enter 键继续执行，或按 Ctrl+C 取消..."
fi

# -------------------- 主流程 --------------------
echo "🧹 执行 scons -c ..."
# source .venv/bin/activate
# scons -c

OP_DIR=$(dirname "$(readlink -f "$0")")

echo "临时创建webcam，防止编译报错"

ln -sfn "$OP_DIR/tools/webcam_mmx" "$OP_DIR/tools/webcam"

echo "🗑️ 删除旧的 .venv 虚拟环境..."
rm -rf .venv

echo "⚙️ 执行 tools/op.sh setup ..."
tools/op.sh setup

echo "🔨 执行 tools/op.sh build ..."
tools/op.sh build

echo "🎉 所有操作完成！"