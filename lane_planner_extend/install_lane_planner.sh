#!/usr/bin/env bash
# =============================================================================
# 脚本名称: install_lane_planner.sh
# 功能描述: 通用文件替换工具（支持多个源文件→目标路径映射）
# 使用方式:
#   cd lane_planner_extend
#   ./install_lane_planner.sh          # 安装（首次备份原始文件）
#   ./install_lane_planner.sh --rollback   # 回滚到最初的文件
# =============================================================================

set -e

# 颜色
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 获取脚本所在目录（即 lane_planner_extend）
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# OpenPilot 根目录（脚本的上一级）
OPENPILOT_ROOT="$SCRIPT_DIR/.."

# 检查根目录是否正确（必须包含 selfdrive 子目录）
if [ ! -d "$OPENPILOT_ROOT/selfdrive" ]; then
    echo -e "${RED}错误:${NC} 未找到 openpilot 根目录（预期为 $OPENPILOT_ROOT）。"
    echo "请确保脚本位于 lane_planner_extend 目录，且该目录与 selfdrive 同级。"
    exit 1
fi

# =============================================================================
# 文件映射列表（格式：源文件名:目标相对路径）
# 源文件位于脚本所在目录，目标路径相对于 openpilot 根目录
# =============================================================================
MAPS=(
    "lateral_planner.py:selfdrive/controls/lib/lane_planner.py"
    "lane_planner_2.py:selfdrive/controls/lib/lane_planner_2.py"
    # "interface.py:opendbc/car/byd/interface.py"
    # 如需添加更多，按此格式继续追加
)

# 备份文件后缀
ORIGINAL_SUFFIX=".original"

# -----------------------------------------------------------------------------
# 安装
# -----------------------------------------------------------------------------
install() {
    echo -e "${GREEN}>>> 开始安装文件（映射模式）${NC}"
    for entry in "${MAPS[@]}"; do
        src_file="${entry%%:*}"          # 冒号前为源文件名
        rel_path="${entry#*:}"           # 冒号后为目标相对路径
        source="$SCRIPT_DIR/$src_file"
        target="$OPENPILOT_ROOT/$rel_path"
        original="$target$ORIGINAL_SUFFIX"

        # 检查源文件是否存在
        if [ ! -f "$source" ]; then
            echo -e "${RED}错误:${NC} 源文件不存在: $source"
            exit 1
        fi

        # 检查目标目录是否存在（若不存在则创建）
        target_dir="$(dirname "$target")"
        if [ ! -d "$target_dir" ]; then
            echo -e "${YELLOW}创建目标目录:${NC} $target_dir"
            mkdir -p "$target_dir"
        fi

        # 备份原始文件（仅当目标文件存在且尚未备份时）
        if [ -f "$target" ] && [ ! -f "$original" ]; then
            echo -e "${YELLOW}首次备份:${NC} $target -> $original"
            cp "$target" "$original"
        elif [ -f "$target" ]; then
            echo -e "${YELLOW}原始备份已存在，跳过备份。${NC}"
        else
            echo -e "${YELLOW}目标文件不存在，直接创建。${NC}"
        fi

        # 复制新文件
        echo -e "${GREEN}复制:${NC} $source -> $target"
        cp "$source" "$target"
    done
    echo -e "${GREEN}>>> 安装完成！${NC}"
}

# -----------------------------------------------------------------------------
# 回滚到最初的文件
# -----------------------------------------------------------------------------
rollback() {
    echo -e "${GREEN}>>> 开始回滚到最初的文件${NC}"
    for entry in "${MAPS[@]}"; do
        rel_path="${entry#*:}"
        target="$OPENPILOT_ROOT/$rel_path"
        original="$target$ORIGINAL_SUFFIX"
        if [ -f "$original" ]; then
            echo -e "${YELLOW}恢复:${NC} $original -> $target"
            cp "$original" "$target"
        else
            echo -e "${RED}警告:${NC} 没有找到原始备份 $original，跳过。"
        fi
    done
    echo -e "${GREEN}>>> 回滚完成！${NC}"
}

# -----------------------------------------------------------------------------
# 主入口
# -----------------------------------------------------------------------------
case "$1" in
    --rollback|-r)
        rollback
        ;;
    --help|-h)
        cat <<EOF
用法: $0 [选项]

选项:
  (无参数)        安装（首次会备份原始文件，之后只覆盖）
  --rollback, -r  回滚到最初的文件（从 .original 恢复）
  --help, -h      显示此帮助

映射列表定义在脚本内的 MAPS 数组中，格式：源文件名:目标相对路径
示例:
  MAPS=(
    "lateral_planner.py:selfdrive/controls/lib/lane_planner.py"
    "interface.py:opendbc/car/byd/interface.py"
  )
EOF
        exit 0
        ;;
    *)
        install
        ;;
esac
exit 0