#!/bin/sh
# 計算パッケージの arm64 向けの機械語に、積と和をまとめる命令がないことを確かめる。
# あれば、その積を float64() で囲む。
set -eu
cd "$(dirname "$0")/.."
bad=0
for p in mat kf lambda; do
	n=$(GOARCH=arm64 go build -gcflags=-S "./internal/$p" 2>&1 | grep -cE 'FN?M(ADD|SUB)[SD]' || true)
	if [ "$n" -ne 0 ]; then
		echo "internal/$p: 積と和をまとめた命令が $n 個あります" >&2
		bad=1
	fi
done
exit $bad
