#!/bin/sh
# 測位の計算が、入出力と実行の流れのパッケージに依存していないことを確かめる(設計書の依存の規則)。
set -eu
cd "$(dirname "$0")/.."
bad=$(go list -deps ./internal/engine/... | grep -E '/internal/(stream|postproc|rtserver|console)$' || true)
if [ -n "$bad" ]; then
	echo "internal/engine が、次のパッケージに依存しています:" >&2
	echo "$bad" >&2
	exit 1
fi
