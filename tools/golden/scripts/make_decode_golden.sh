#!/usr/bin/env bash
# 解読の正解データを作る。使い方: make_decode_golden.sh <MALIBのルート> <作業フォルダ> <データの置き場所> <出力先>
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd); malib=$(cd "$1" && pwd); mkdir -p "$2" "$4"
work=$(cd "$2" && pwd); data=$(cd "$3" && pwd); out=$(cd "$4" && pwd)
objs=(); for o in "$malib"/app/consapp/rnx2rtkp/gcc/*.o; do case $o in */rnx2rtkp.o|*/postpos.o) ;; *) objs+=("$o");; esac; done
gcc -O1 -w -I"$malib/src" -DTRACE -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN -DNFREQ=10 -DNEXOBS=5 \
  "$here/csrc/decode_dump.c" "${objs[@]}" -lm -lrt -o "$work/decode_dump"
export GLIBC_TUNABLES=glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4 LC_ALL=C TZ=UTC
cd "$data"
n=0
# 名前 形式 ファイル 開始日 開始時刻 秒数
while read -r name fmt file day hms sec; do
  [ -z "$name" ] && continue
  "$work/decode_dump" "$fmt" "$file" "$day" "$hms" "$sec" > "$out/$name.jsonl"
  [ -s "$out/$name.jsonl" ] || { echo "エラー: $name が空" >&2; exit 1; }
  n=$((n+1))
done <<'L'
rinex3-obs-gode     rinex igs/GODE00USA_R_20262170000_01D_30S_MO.rnx 2026/08/05 00:00:00 1800
rinex3-obs-tid1     rinex igs/TID100AUS_R_20262170000_01D_30S_MO.rnx 2026/08/05 00:00:00 1800
rinex3-obs-mizu     rinex igs/MIZU00JPN_R_20262170000_01D_30S_MO.rnx 2026/08/05 00:00:00 1800
rinex2-obs-gode     rinex igs/gode2170.26o 2026/08/05 00:00:00 1800
rinex4-obs-dae2     rinex igs/DAE200KOR_R_20262170000_01D_30S_MO.rnx 2026/08/05 00:00:00 1800
rinex3-nav          rinex igs/BRDC00IGS_R_20262170000_01D_MN.rnx 2026/08/05 00:00:00 86400
rinex4-nav          rinex igs/BRD400DLR_S_20262170000_01D_MN.rnx 2026/08/05 00:00:00 86400
rtcm3-tid1          rtcm3 rtcm3/TID100AUS_20262170000_01H_30S.rtcm3 2026/08/05 00:00:00 3600
binex-tksc          binex malib/TKSC_20260805000000.bnx 2026/08/05 00:00:00 300
l6e-prn204-2026     l6 malib/PRN204L6QZS_20260805000000.l6 2026/08/05 00:00:00 600
l6d-prn201-2026     l6 malib/PRN201L6QZS_20260805000000.l6 2026/08/05 00:00:00 600
l6e-prn209-2024     l6 malib/2024235L.209.l6 2024/08/22 11:00:00 600
L
cd "$out"; sha256sum *.jsonl > SHA256SUMS
echo "解読の正解データ: $n種類、$(cat *.jsonl | wc -l)行、$(du -sh . | cut -f1)"
