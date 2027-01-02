#!/bin/sh
# rtkrcv を決まった順に実行するプログラムを作る。使い方: build_replay.sh MALIB 出力先
set -eu
malib=$1 out=$2
here=$(cd "$(dirname "$0")/.." && pwd)
app=$malib/app/consapp/rtkrcv
[ -x "$app/gcc/rtkrcv" ] || make -s -C "$app/gcc" rtkrcv
objs=$(ls "$app"/gcc/*.o | grep -v -e /rtkrcv.o -e /rtksvr.o)
mkdir -p "$(dirname "$out")"
# 最適化の指定は、同梱の makefile に合わせる
gcc -O3 -mcmodel=large -w -I"$malib/src" -I"$app" -DTRACE -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN \
  -DNFREQ=10 -DNEXOBS=5 -DPROGNAME='"rtkrcv"' -DSVR_REUSEADDR "$here/csrc/rtkrcv_replay.c" $objs -lm -lrt -lpthread -o "$out"
