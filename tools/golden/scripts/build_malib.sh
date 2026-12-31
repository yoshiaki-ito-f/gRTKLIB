#!/usr/bin/env bash
# MALIBを固定した版で取得し、同梱のmakefileどおりにビルドする。
# 使い方: build_malib.sh <作業フォルダ> [変種]
#   変種: base(既定、makefileどおり) o0 o2 fma fast … base以外は基準値の計測だけに使う
#   fma: 積和演算を使う  fast: さらに計算順序の入れ替えを許す(-ffast-math)
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd); . "$here/versions.env"
work=$(mkdir -p "$1" && cd "$1" && pwd); variant=${2:-base}
src=$work/malib-$variant

if [ ! -d "$src/.git" ]; then
  git -c advice.detachedHead=false clone -q --depth 1 -b "$MALIB_TAG" "${MALIB_MIRROR:-$MALIB_URL}" "$src"
fi
[ "$(git -C "$src" rev-parse HEAD)" = "$MALIB_COMMIT" ] || { echo "エラー: MALIBのコミットが違います" >&2; exit 1; }
[ "$(git -C "$src" rev-parse 'HEAD^{tree}')" = "$MALIB_TREE" ] || { echo "エラー: MALIBの内容が違います" >&2; exit 1; }
[ -z "$(git -C "$src" status --porcelain -uno)" ] || { echo "エラー: $src のソースが変更されています" >&2; exit 1; }

case $variant in
  base) sub=() ;;
  o0)   sub=(-O3 -O0) ;;
  o2)   sub=(-O3 -O2) ;;
  fma)  sub=(-O3 "-O3 -march=haswell -ffp-contract=fast") ;;
  fast) sub=(-O3 "-O3 -march=haswell -ffast-math") ;;
  *) echo "知らない変種: $variant" >&2; exit 2 ;;
esac
apps=(rnx2rtkp); [ "$variant" = base ] && apps+=(rtkrcv)
for app in "${apps[@]}"; do
  d=$src/app/consapp/$app/gcc
  if [ ${#sub[@]} -eq 0 ]; then
    make -s -C "$d" -j"$(nproc)" CC=gcc >"$work/build-$variant-$app.log" 2>&1
  else   # ソースは変えず、最適化の指定だけを差し替えたmakefileを標準入力から渡す
    sed "s/${sub[0]}/${sub[1]}/" "$d/makefile" | make -s -C "$d" -j"$(nproc)" CC=gcc -f - >"$work/build-$variant-$app.log" 2>&1
  fi || { tail -20 "$work/build-$variant-$app.log" >&2; exit 1; }
done
gccv=$(gcc -dumpfullversion); libc=$(getconf GNU_LIBC_VERSION | cut -d' ' -f2); arch=$(uname -m)
if [ "$gccv/$libc/$arch" != "$GOLDEN_GCC/$GOLDEN_GLIBC/$GOLDEN_ARCH" ]; then
  echo "注意: gcc $gccv / glibc $libc / $arch は、正解データの環境(gcc $GOLDEN_GCC / glibc $GOLDEN_GLIBC / $GOLDEN_ARCH)と違います" >&2
fi
echo "$src"
