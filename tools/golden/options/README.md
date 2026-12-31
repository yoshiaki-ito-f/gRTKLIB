# 設定242件の対応表

MALIB v1.3.0の設定表を、ソースの写しではなく、ビルドした実物から書き出したもの。共通189件、rtkrcv固有53件。

- `options.json`: ビルドしたMALIBから書き出した表。Goのconfigパッケージが読むのは`internal/config/options.json`で、内容は同じ。作り直して差が出たら、そちらにも写す
- `options.csv`: 人が読むための一覧(内容は同じ)
- 作り直し: `make options`

## options.jsonの項目

| キー | 意味 |
|---|---|
| `name` | 設定ファイルの項目名 |
| `command` | `both`(rnx2rtkpとrtkrcv)または`rtkrcv` |
| `kind` | `int`、`float`、`string`、`enum`、`bitmask`(10進のビット和)、`snr_table`(pos1-snrwthres_*) |
| `default` | 設定ファイルに書かなかったときの値(MALIBの書式の文字列) |
| `default_value` | `enum`の既定値の番号 |
| `default_rnx2rtkp_no_k` | `-k`なしのrnx2rtkpだけで違う既定値(5件) |
| `unit` | 設定ファイルに書くときの単位。`deg`の項目のうち仰角マスク3件と`ant*-pos*`は、内部ではラジアンやECEFに直す |
| `enum` | 番号、名前、`scope`(`required`、`later`=後続、`unsupported`=対象外) |
| `bits` | `bitmask`の各ビット |
| `max_bytes` | MALIBの格納先に入る最大バイト数。MALIBは長さを調べない |
| `scope` | `required`または`later`(INS統合とSBASの項目) |
| `repeatable` | 同じ項目を複数行書けるもの |
| `malib_unused` | MALIBが読むだけで使わない項目(3件) |
| `malib_bug` | MALIBと違う動作にする項目。`note`に内容を書いた |
| `malib_invalid` | 不正な値を実際に与えたMALIBの結果。`null`は拒否。`empty`は空、`garbage`は`zzz`、`trailing`は`1abc`、`leading_space`は先頭に空白のある`1`、`negative`は`-1`、`huge`は`99999` |

## 読み込みの規則

| 入力 | MALIB v1.3.0 | Go版 |
|---|---|---|
| `#`より後ろ | 注釈。値の中の`#`でも切れる | 同じ。シリアルの`port#tcp`は設定ファイルに書けないので、注意として残す |
| `=`が無い行 | 標準エラーに警告して続ける | 同じ |
| 知らない項目名 | 黙って飛ばす | 行番号付きで警告する。rtkrcv用の項目をrnx2rtkpに渡した場合は警告しない |
| 項目名の一部だけ | 部分一致で、表の先頭に近い項目に入る(`pos1`と書くとpos1-posmodeになる) | 完全一致だけ。それ以外は知らない項目として警告 |
| 同じ項目が2回 | 後の行が有効 | 同じ |
| 列挙値 | 名前の前方一致(`kine`も通る)、または番号 | 名前の完全一致、または番号 |
| 列挙値の番号や名前が無いもの | 警告し、元の値を保つ | 同じ |
| 列挙値が空 | 表の先頭の値になる | 値は同じにし、警告する |
| 列挙値の前に空白 | 警告し、元の値を保つ | 同じ |
| 数値が空、または数字でない | 黙って0になる | 警告し、元の値を保つ |
| 数値の後ろに余分な文字(`1abc`) | 黙って`1`になる | 警告し、元の値を保つ |
| `nan`、`inf` | 実数の項目では通る | 警告し、元の値を保つ |
| 範囲外の値(負の仰角など) | 調べない | 初版では調べない。範囲は計算側の実装時に決める |
| 長すぎる文字列 | 隣のメモリを壊す | `max_bytes`を超えたらエラー |
| 後続、対象外の列挙値 | 動く | 名前を示して、処理の前にエラーで止める |

警告しても処理は続ける。MALIBと値が変わるのは不正な入力のときだけなので、正しい設定ファイルを使う正解データとの比較には影響しない。

## 設定ファイルを読み直すとき

rtkrcvの`load`は既定値に戻してから読むが、次の項目は戻らず、前の値が残る: `file-ionofile`、`file-eopfile`、`file-elmaskfile`、`file-tempdir`、`file-fcbfile`、`file-biafile`、`file-maskfile`、`file-exclsatsfile`、`file-pppkf`、`pos1-snrmask_L1`/`L2`/`L5`、rtkrcv固有の53件。Go版では、共通の189件は必ず既定値に戻す。rtkrcv固有の項目は、MALIBと同じく前の値を残す。

## 見つかった不具合

設計書10章の4件に加え、今回2件が見つかった。どちらも実物で確認した。

1. `pos2-maxbiasdt`: 整数として書き込むが、格納先はdouble。600と書くと約3e-321になり、BIAS-SINEXとFCBの有効期限が働かない。
2. `pos2-maskobj`: 格納先が4バイトしかなく、8文字以上で隣の`pos1-snrwthres`を壊す(4〜7文字は構造体のすき間に収まる)。
