# gRTKLIB

[MALIB](https://github.com/JAXA-SNU/MALIB) v1.3.0(コミット f543fd8)の `rnx2rtkp` と `rtkrcv` を Go で再実装するプロジェクトです。設定ファイル、引数、出力の書式は MALIB と互換にします。

開発中です。いまは土台のパッケージだけがあり、測位はまだできません。

## 構成

| 場所 | 内容 |
|---|---|
| `internal/gtime` | 時刻と時刻系 |
| `internal/coord` | 座標変換、天球座標系から地球座標系への変換、ジオイド |
| `internal/mat` | 行列の積、逆行列、最小二乗 |
| `internal/gnss` | 衛星番号、信号、周波数、観測値、衛星と観測の選択 |
| `internal/navstore` | 放送暦と補正の型、保管 |
| `internal/decode/rinex` | RINEX 2、3、4 の観測、航法、時計の解読 |
| `internal/decode/rtcm3` | RTCM3 の観測、放送暦、観測点、SSR の解読 |
| `internal/decode/qzsl6` | QZSS L6 の MADOCA-PPP の補正(L6E、L6D)の解読 |
| `internal/decode/bits` | ビット単位の読み取りと検査符号 |
| `internal/config` | 設定242件の読み書き |
| `internal/kf` | カルマンフィルタ。使っている状態だけを詰めて持つ |
| `internal/solution` | 測位解と、位置、NMEA、統計の出力 |
| `internal/golden` | MALIB から作った正解データを試験で読む |
| `cmd/kfreplay`、`tools/kfproto` | フィルタの計算を MALIB と比べる道具 |

## 試験

```sh
go vet ./...
go test ./...
```

MALIB との比較には、MALIB の関数を直接呼んで作った正解データを使います。データはリポジトリに含めません。`testdata/golden-func/` に置くか、環境変数 `MALIB_GOLDEN_FUNC` で場所を指定してください。無ければ、比較の試験だけを飛ばします。

解読の比較には、入力ファイルの場所 `MALIB_DATA` と、MALIB の解読結果の場所 `MALIB_GOLDEN_DECODE` も指定します。

## MALIB との意図した差分

正しい入力では結果が変わらない範囲で、MALIB の不具合を直しています。

| 場所 | MALIB の動作 | gRTKLIB の動作 |
|---|---|---|
| RINEX 観測のエポックフラグ 6 | 修正済みスリップの記録を観測として読む | 読み飛ばす |
| RINEX オプションの位相の補正(`-GL2X=0.25` など) | 同じ信号の擬似距離、ドップラー、信号強度と、欠測にも足す | 位相の観測があるときだけ足す |
| RTCM3 MSM の未定義の信号 | 観測コードの無い値で、先頭の周波数を上書きする | 使わない |
| RTCM3 MSM の LLI | スリップと半周期の不確定が重なると 4 になる | 両方の印を立てる(3) |
| RTCM3 SSR の対応の無い信号のバイアス | 配列の外に書き、高頻度の時計補正や別の信号の値を壊す | 使わない |
| RTCM3 1007、1008、1033 の31文字を超える文字列 | 後ろの項目の位置がずれる | 位置をずらさずに読む |
| L6E の範囲外の衛星と未定義の信号 | 配列の外に書く | 使わない |
| L6D のデータ部が8個以上のメッセージ | つなげる位置を誤る | 正しくつなげる |

## 計算の再現性

行列とフィルタは MALIB と同じ順序で足し合わせ、結果はビット単位で一致します。arm64 などでは Go コンパイラが積と和を1命令にまとめ、最終桁が変わることがあるので、積を `float64()` で囲んで防いでいます。`tools/check-fma.sh` がこれを検査します。三角関数などは C と Go で実装が違うため、最終桁までは一致しません。

## ライセンス

BSD 2条項ライセンスです。MALIB と RTKLIB の著作権表示は [LICENSE](LICENSE) にあります。
