#!/usr/bin/env bash
# 関数単位の正解データを作る。使い方: make_func_golden.sh <MALIBのルート> <作業フォルダ> <出力先>
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd); malib=$(cd "$1" && pwd); mkdir -p "$2" "$3"
objs=(); for o in "$malib"/app/consapp/rnx2rtkp/gcc/*.o; do case $o in */rnx2rtkp.o|*/postpos.o) ;; *) objs+=("$o");; esac; done
gcc -O1 -w -I"$malib/src" -DTRACE -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN -DNFREQ=10 -DNEXOBS=5 \
  "$here/csrc/func_golden.c" "${objs[@]}" -lm -lrt -o "$2/func_golden"
# CPUによる数学関数の切り替え(FMA版)を止め、どのx86-64でも同じ値にする
GLIBC_TUNABLES=glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4 LC_ALL=C TZ=UTC "$2/func_golden" "$3"
(cd "$3" && sha256sum *.jsonl > SHA256SUMS)
echo "関数の正解データ: $(cat "$3"/*.jsonl | wc -l)件、$(ls "$3"/*.jsonl | wc -l)関数"
