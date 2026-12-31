# フィルタの比較

MALIB の PPP が行った状態の初期化、複製、フィルタ計算を記録し、同じ操作を C と Go で再生して、結果と所要時間を比べる。

1. MALIB v1.3.0 の写しに `python3 patch.py <写し>` で記録の処理を足す。
2. `app/consapp/rnx2rtkp/gcc` で `make` し、環境変数 `KFREC=<記録ファイル>` を付けて PPP を実行する。測位結果は元の MALIB と変わらない。
3. Go 側: `go run ./cmd/kfreplay <記録ファイル>`。エポックごとに状態と共分散を記録と比べる。
4. C 側: `creplay.c` を、`rnx2rtkp.o` と `postpos.o` を除く MALIB のオブジェクトとリンクし、`creplay <記録ファイル> <状態数>` を実行する。状態数は4周波 PPP で 1135。

C 側の時間は計画行列の組み立てを含み、Go 側は含まない。
