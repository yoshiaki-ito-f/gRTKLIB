# MALIB v1.3.0の正解データ

RTKLIB Go換装の比較試験で使う正解データを、同じ手順で何度でも作り直すためのもの。設計書12章「準備」にあたる。

## 使い方

```
make                                   # すべて作って、記録したSHA-256と照合する(4コアで約8分)
make SEED=/path/igs-testdata_2026-08-05  # 取得済みのIGS点データを使う(照合は同じ)
make WORK=/path                        # 作業場所を変える(既定は./work、約1.5 GB)
make threshold                         # RTKの合格基準を計測し直す(4コアで約15分)
```

必要なもの: Linux x86-64、gcc、make、Python 3.10以上(venv)、git。

| 作られるもの | 内容 | 大きさ |
|---|---|---|
| `work/golden/` | rnx2rtkpの全体比較。36シナリオの`.pos`、残差と状態(`-y 2`)、PPPの状態ベクトル(`-opkf 1`、2シナリオ) | 95 MB |
| `work/golden-func/` | 関数単位。65関数、18,141件([説明](golden-func.README.md)) | 4.4 MB |
| `work/golden-decode/` | 解読後の観測、暦、SSR、L6Dの電離層補正。12種類 | 42 MB |
| `options/` | 設定242件の対応表([説明](options/README.md)) | リポジトリに含む |

Goの試験は、環境変数`MALIB_GOLDEN_FUNC`(または`testdata/golden-func`)から関数単位の正解データを読む。例: `MALIB_GOLDEN_FUNC=$PWD/tools/golden/work/golden-func go test ./...`

## リポジトリに置くもの

検証用データと正解データは含めない(設計書13章)。置くのは次だけ。

- `versions.env`: MALIBのコミットとツリーのハッシュ
- `data/sources.json`: 取得元のURLとSHA-256
- `scenarios/`: 設定ファイルとシナリオの一覧
- `expected/`: 正解データのSHA-256
- `scripts/`、`csrc/`: 手順

`scenarios/`の設定ファイルのうち2つ(rnx2rtkp_sample.conf、pppar_mizu.conf)は、MALIB同梱の設定をもとにしている。MALIBのライセンス表示は`scenarios/LICENSE-MALIB.txt`にある。

## 再現性のための決まり

- **ビルド**: 同梱のmakefileをそのまま使う。ソースは1行も変えない。変更があれば止まる。
- **環境**: 正解データはgcc 13.3.0、glibc 2.39、x86-64で作った。違う環境では警告を出す。その場合`make verify`は一致しないことがある。
- **数学関数**: glibcはCPUによってFMA版のsinやexpに切り替わり、結果の最終桁が変わる。どのx86-64でも同じ結果になるよう、FMA版を止めて実行する。
- **パス**: `.pos`のヘッダーに入力ファイル名が残るため、相対パスで渡す。

## 使わない設定

設計書10章の不具合を踏まないよう、信号のL1C/A-L2、`inpstrN-ssr=off`、`pos2-maxbiasdt`、`pos2-maskobj`はシナリオで使っていない。

次の4点は、作る途中で分かったMALIBの動作である。

- `-opkf`を付けて`file-pppkf`を指定しないと、異常終了する。シナリオでは必ず指定している。
- RTKでBeiDouを加えると、TID1–STR1では30分間の全エポックで解が出なかった。先頭の3エポックを調べると、最初の単独測位がカイ二乗検定で棄却されていた。`rtk-allsys`では`pos2-ign_chierr=on`にしている。
- 30秒間隔のデータで`pos1-dynamics=on`にすると、721エポック中706エポックで位置が直前と同じまま動かなかった。1 Hzでは起きないため、`rtk-dynamics`は1 Hzのデータを使っている。
- 電離層を推定しないPPP(`pos1-ionoopt=dual-freq`など)で`pos2-ionocorr=on`にすると、広域電離層補正を関係のない状態に当て、位置がずれる。`ppp-dualfreq-mizu`はこれを踏んでいて、Go版とは最大1.43 m違う。Go版の試験は、`pos2-ionocorr=off`にした`ppp-dualfreq-noionocorr-mizu`と比べる。

`ppp-option`の6シナリオは、PPPの設定違い(2周波の線形結合、動きのモデル、座標固定、段階的なAR、代替の測位)を確かめるために、あとから加えた。

## RTKの合格基準

IGS点のデータでの計測をもとに、仮の値だった1 mmを次の基準に確定した(2026-12-31)。

- 全エポックで、3次元の位置の差が**0.5 mm以下**
- 解の種別と衛星数の不一致が0件、エポックの欠けが0件
- 標準偏差の列は判定に使わない
- 前後方向の結合解は、FLOATの位置を判定に使わない。前向きと後ろ向きの解をそれぞれ判定し、結合の計算は関数単位で確かめる

### 計測の方法と結果

同じMALIBを、浮動小数点の丸めだけが変わる条件で動かし、基準(`-O3`、FMAなし)との差を取った。Go版を正しく移植しても残る差の目安になる。まだGo版そのものとの差ではない。

| 条件 | 種別・衛星数の不一致 | 位置の差の最大(結合解のFLOATを除く) |
|---|---|---|
| `-O2` | 0 | 0 |
| glibcのFMA版の数学関数 | 0 | 0.111 mm |
| コンパイラのFMA命令 | 0 | 0.111 mm |
| `-ffast-math`とFMA命令 | 0 | 0.111 mm |

- `.pos`の緯度経度は1e-9度(約0.11 mm)、高さは0.1 mm刻みなので、0.111 mmは最終桁が1つ違うだけの差である。0.5 mmはその4倍以上の余裕がある。
- 標準偏差の列は、位置が一致していても最大11.7 mm違った。共分散の更新で桁落ちしているためと推定している。
- `rtk-combined`のFLOAT 206エポックは最大197 mm違った。FIXの差は0。桁落ちした共分散が前後の解の重みになるためと推定している。
