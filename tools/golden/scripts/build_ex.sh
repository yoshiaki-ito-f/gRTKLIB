#!/usr/bin/env bash
# RTKLIB EXを固定した版で取得し、str2strを同梱のmakefileどおりにビルドする。
# 使い方: build_ex.sh <作業フォルダ>
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd); . "$here/versions.env"
work=$(mkdir -p "$1" && cd "$1" && pwd); src=$work/rtklib-ex

if [ ! -d "$src/.git" ]; then
  git init -q "$src"
fi
if ! git -C "$src" rev-parse -q --verify HEAD >/dev/null; then
  git -C "$src" fetch -q --depth 1 "${RTKLIB_EX_MIRROR:-$RTKLIB_EX_URL}" "$RTKLIB_EX_COMMIT"
  git -C "$src" -c advice.detachedHead=false checkout -q FETCH_HEAD
fi
[ "$(git -C "$src" rev-parse HEAD)" = "$RTKLIB_EX_COMMIT" ] || { echo "error: unexpected RTKLIB EX commit" >&2; exit 1; }
[ "$(git -C "$src" rev-parse 'HEAD^{tree}')" = "$RTKLIB_EX_TREE" ] || { echo "error: unexpected RTKLIB EX contents" >&2; exit 1; }
[ -z "$(git -C "$src" status --porcelain -uno)" ] || { echo "error: source in $src has been modified" >&2; exit 1; }
make -s -C "$src/app/consapp/str2str/gcc" -j"$(nproc)" CC=gcc >"$work/build-ex.log" 2>&1 || { tail -20 "$work/build-ex.log" >&2; exit 1; }
echo "$src"
