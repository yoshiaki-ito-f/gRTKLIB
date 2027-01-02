#!/usr/bin/env bash
# RTKLIB EXのRTCM3の符号化と、形式の変換の正解データを作る。使い方: make_ex_golden.sh <EXのルート> <作業フォルダ> <データの置き場所> <出力先>
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd); ex=$(cd "$1" && pwd); mkdir -p "$2" "$4"
work=$(cd "$2" && pwd); data=$(cd "$3" && pwd); out=$(cd "$4" && pwd)
# ドライバーは streamsvr.c を取り込むので、そのオブジェクトは使わない
objs=(); for o in "$ex"/app/consapp/str2str/gcc/*.o; do case $o in */str2str.o|*/streamsvr.o) ;; *) objs+=("$o");; esac; done
for name in rtcm3_encode convert; do
  gcc -std=gnu99 -O1 -w -I"$ex/src" -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN -DTRACE -DNFREQ=4 -DNEXOBS=3 \
    "$here/csrc/$name.c" "${objs[@]}" -lm -lpthread -o "$work/$name"
done
export GLIBC_TUNABLES=glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4 LC_ALL=C TZ=UTC
"$work/rtcm3_encode" synthetic 2016 > "$out/rtcm3-synthetic.jsonl" &
"$work/rtcm3_encode" rtcm3 "$data/rtcm3/TID100AUS_20262170000_01H_30S.rtcm3" 2000 > "$out/rtcm3-tid1.jsonl"
"$work/rtcm3_encode" binex "$data/malib/TKSC_20260805000000.bnx" 900 > "$out/rtcm3-binex.jsonl"
wait $!
while read -r name fmt file size sta msgs; do
  case $name in ''|'#'*) continue ;; esac
  "$work/convert" "$fmt" "$data/$file" "$size" "$sta" "$msgs" > "$out/convert-$name.rtcm3"
  [ -s "$out/convert-$name.rtcm3" ] || { echo "error: $name is empty" >&2; exit 1; }
done < "$here/scenarios/convert.txt"
cp "$here/scenarios/convert.txt" "$out/"
cd "$out"; sha256sum *.jsonl convert* > SHA256SUMS
echo "RTKLIB EX golden data: $(ls *.jsonl | wc -l) encoding and $(ls *.rtcm3 | wc -l) conversion files, $(du -sh . | cut -f1)"
