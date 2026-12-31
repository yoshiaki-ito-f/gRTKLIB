# 関数単位の正解データ(golden-func)

MALIB v1.3.0の関数を直接呼んで作った。65関数、18,141件。1関数1ファイルのJSON Linesで、1行に`in`と`out`を持つ。

- 実数は`%a`の16進浮動小数点の文字列。Goでは`strconv.ParseFloat`でそのまま読める
- 行列は列優先の1次元配列
- `gtime_t`は`{"time":整数秒,"sec":"端数"}`
- 作り直し: `make golden-func`。同じgccとglibcなら、すべてのバイトが一致する

## 注意

- glibcの数学関数はCPUによってFMA版に切り替わり、最終桁が変わる。正解データはFMA版を使わずに作った。使った場合に変わる行は18,141件中4件(dops 1、eci2ecef 1、sunmoonpos 2)。
- Goの数学関数はglibcと実装が違うので、三角関数などを通る値はビット一致を求めず、相対誤差で比べる。
- `time2str`は、桁数が合わない`outsols`の時刻(`timeu`が-1や13)も含む。
- `outnmea_rmc`と`outsols`のNMEA形式は、速度が1 m/s未満のとき前回の方位を出す。方位はプロセス内で引き継がれるので、行の順(`outsols`は`seq`の順、その後に`outnmea_rmc`)に処理する。`outsols`の先頭から方位0で始まる。Go版ではセッションの状態にする。
- `adjgpsweek`は実行時の時計を読むため、正解データに入れていない。式は `week+(w-week+1)/1024*1024`(整数の割り算、wは現在のGPS週で1560未満なら1560)。
- `testelmask`のマスクは `elmask[i]=(i*37)%300`(0.1度単位)。
