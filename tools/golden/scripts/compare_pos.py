#!/usr/bin/env python3
"""2組の.posを比べる。使い方: compare_pos.py <基準の正解データ> <比べる方> [--limit mm] [--json 出力]
緯度経度高さ(度)の.posだけを対象とする。--limitを付けると、欠けたシナリオ、種別か衛星数の不一致、超過のどれかがあれば終了コード1。"""
import json, math, pathlib, sys
a = sys.argv[1:]; lim = js = None
if '--limit' in a: i = a.index('--limit'); lim = float(a[i + 1]); del a[i:i + 2]
if '--json' in a: i = a.index('--json'); js = a[i + 1]; del a[i:i + 2]
A, B = map(pathlib.Path, a)
def load(p):
    r = {}
    for l in open(p):
        if l[0] in '%\n': continue
        f = l.split(); lat, lon, h = math.radians(float(f[2])), math.radians(float(f[3])), float(f[4])
        n = 6378137.0 / math.sqrt(1 - 0.0066943799901413165 * math.sin(lat) ** 2)
        r[f[0] + ' ' + f[1]] = ((n + h) * math.cos(lat) * math.cos(lon), (n + h) * math.cos(lat) * math.sin(lon), (n * (1 - 0.0066943799901413165) + h) * math.sin(lat), int(f[5]), int(f[6]), max(map(float, f[7:10])), float(f[14]), [float(v) for v in f[7:10]])
    return r
Q = {1: 'FIX', 2: 'FLOAT', 4: 'DGPS', 5: 'SINGLE', 6: 'PPP'}; rows = []; bad = 0
print(f"{'シナリオ':22s} {'数':>5s} {'欠け':>4s} {'種別違い':>6s} {'衛星数違い':>6s} {'差あり':>6s} {'最大mm':>9s} {'標準偏差mm':>6s} {'比':>4s}  種別ごとの最大mm")
for d in sorted(A.iterdir()):
    if d.name.startswith('format') or not (d / 'out.pos').exists(): continue
    if not (B / d.name / 'out.pos').exists(): print(f'{d.name:22s} 比べる方に結果がない'); bad += 1; continue
    x, y = load(d / 'out.pos'), load(B / d.name / 'out.pos'); k = sorted(x.keys() & y.keys())
    miss = len(x.keys() ^ y.keys()); st = sum(x[t][3] != y[t][3] for t in k); ns = sum(x[t][4] != y[t][4] for t in k)
    D = [(math.dist(x[t][:3], y[t][:3]) * 1e3, x[t][3], t) for t in k if x[t][3] == y[t][3]]
    by = {Q[q]: round(max(v[0] for v in D if v[1] == q), 3) for q in Q if any(v[1] == q for v in D)}
    sd = max(abs(p - q) for t in k if x[t][3] == y[t][3] for p, q in zip(x[t][7], y[t][7])) * 1e3
    ra = max((abs(x[t][6] - y[t][6]) for t in k if x[t][3] == y[t][3]), default=0)
    mx = max(D); big = sum(v[0] > 1e-3 for v in D)
    # 結合解のFLOATは、丸め誤差で決まる共分散が重みになるため、位置を判定しない(README参照)
    J = max((v[0] for v in D if not (d.name == 'rtk-combined' and v[1] != 1)), default=0)
    bad += bool(miss or st or ns or (lim is not None and J > lim))
    rows.append(dict(name=d.name, epochs=len(k), missing=miss, stat=st, ns=ns, sd_max_mm=round(sd, 2), ratio_max=round(ra, 2), changed=big, over1=sum(v[0] > 1 for v in D), max_mm=round(mx[0], 3), by=by, at=mx[2]))
    print(f'{d.name:22s} {len(k):5d} {miss:4d} {st:6d} {ns:6d} {big:6d} {mx[0]:9.3f} {sd:8.1f} {ra:6.1f}  {by}')
if js: pathlib.Path(js).write_text(json.dumps(rows, ensure_ascii=False, indent=1))
sys.exit(1 if lim is not None and bad else 0)
