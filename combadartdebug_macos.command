#!/usr/bin/env bash
# CombaDART 正常模式参数调试台启动脚本（macOS 版本，可在 Finder 中双击或在终端运行）
set -euo pipefail

ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"

if [ -x "$ROOT/.venv/bin/python" ]; then
    PY="$ROOT/.venv/bin/python"
elif command -v python3 >/dev/null 2>&1; then
    PY="$(command -v python3)"
else
    echo "[DART] 未找到 Python 3，请先安装 Python 3 或创建 .venv 虚拟环境。" >&2
    exit 1
fi

export PYTHONUTF8=1
exec "$PY" "$ROOT/tools/param_tuner_macos.py" "$@"
