#!/bin/bash
# Finder 双击，选一镖的目录。全部计算和文件写入由 plot_flight.py 完成。
set -eu
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:/opt/homebrew/bin:/usr/local/bin:$PATH"
record=$(osascript -e 'POSIX path of (choose folder with prompt "选择一镖的 REC 目录（卡上原始目录或本地记录均可）")') || exit 0
record=${record%/}
case "${record##*/}" in source|decoded) record=${record%/*} ;; esac
if command -v uv >/dev/null; then
    uv run tools/plot_flight.py "$record"
else
    python3 tools/plot_flight.py "$record"
fi
open "outputs/${record##*/}/plots"
