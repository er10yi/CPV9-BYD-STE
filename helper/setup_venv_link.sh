#!/bin/bash
export UV_PROJECT_ENVIRONMENT="/home/comma/Desktop/v9_venv"
OP_DIR="${OP_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}"

# 1. 更新 .pth 文件内容为当前 OP_DIR
PTH_FILE="$UV_PROJECT_ENVIRONMENT/lib/python3.12/site-packages/_editable_impl_openpilot.pth"
if [ -f "$PTH_FILE" ]; then
    echo "$OP_DIR" > "$PTH_FILE"
    echo "✅ 已更新 $PTH_FILE 内容为：$OP_DIR"
else
    echo "⚠️ 警告：$PTH_FILE 不存在，请检查虚拟环境路径" >&2
fi

# 2. 创建 .venv 软链接
ln -snf "$UV_PROJECT_ENVIRONMENT" "$OP_DIR/.venv"
echo "✅ venv 链接已创建：$OP_DIR/.venv -> $UV_PROJECT_ENVIRONMENT"