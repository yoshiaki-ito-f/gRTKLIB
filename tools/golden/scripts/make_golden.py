#!/usr/bin/env python3
"""rnx2rtkpの正解データを作る。

使い方: python3 -I make_golden.py <MALIBのルート> <データの置き場所> <出力先> [--only 名前の一部,...] [--libm native]
  glibcの数学関数はCPUによってFMA版に切り替わり、最終桁が変わる。どのx86-64でも同じ結果になるよう、
  既定ではFMA版とAVX2版を使わない。--libm nativeで切り替えを許す(基準値の計測用)
出力: <出力先>/<シナリオ>/{run.conf,out.pos,out.pos.stat,...} と <出力先>/SHA256SUMS
"""
import concurrent.futures as cf, hashlib, os, pathlib, runpy, shutil, subprocess, sys, time

HERE = pathlib.Path(__file__).resolve().parent.parent
a = sys.argv[1:]; opt = {'--only': '', '--libm': ''}
for k in opt:
    if k in a: i = a.index(k); opt[k] = a[i + 1]; del a[i:i + 2]
malib, data, out = (pathlib.Path(x).resolve() for x in a)
exe = malib / 'app/consapp/rnx2rtkp/gcc/rnx2rtkp'
scen = runpy.run_path(str(HERE / 'scenarios/scenarios.py'))['SCENARIOS']
if opt['--only']: scen = [s for s in scen if any(k in s['name'] or k == s['group'] for k in opt['--only'].split(','))]

def run(s):
    d = out / s['name']; shutil.rmtree(d, ignore_errors=True); d.mkdir(parents=True)
    conf = (HERE / 'scenarios' / s['conf']).read_text() + '\n# シナリオの追加分\n' + ''.join(x + '\n' for x in s['set'])
    (d / 'run.conf').write_text(conf)
    # ヘッダーに絶対パスが残らないよう、データの置き場所で、相対パスの入力を渡して実行する
    # -opkfは出力先(file-pppkf)が無いと異常終了する。絶対パスをrun.confに残さないよう、別の設定ファイルで渡す
    used = d / 'run.conf'
    if '-opkf' in s['args']: used = d / 'used.conf'; used.write_text(conf + f"file-pppkf={d}/out.kf\n")
    cmd = [str(exe), '-k', str(used)]
    if s['ts']: cmd += ['-ts', *s['ts']]
    cmd += ['-te', *s['te'], '-y', '2', *s['args'], *s['inputs'], '-o', str(d / 'out.pos')]
    env = {'PATH': os.environ['PATH'], 'LC_ALL': 'C', 'TZ': 'UTC'}
    if opt['--libm'] != 'native': env['GLIBC_TUNABLES'] = 'glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4'
    t = time.time(); r = subprocess.run(cmd, cwd=data, env=env, capture_output=True, text=True)
    pos = d / 'out.pos'
    if used.name == 'used.conf': used.unlink()
    if r.returncode or not pos.exists(): raise SystemExit(f"{s['name']}: 失敗 (終了コード{r.returncode}) {r.stderr[-300:]}")
    rows = [l for l in pos.read_text().splitlines() if l and l[0] != '%']
    if not rows: raise SystemExit(f"{s['name']}: 解が0件")
    return s['name'], len(rows), time.time() - t

def safe(s):
    try: return run(s), None
    except SystemExit as e: return None, str(e)

out.mkdir(parents=True, exist_ok=True)
with cf.ThreadPoolExecutor(max(1, min(4, os.cpu_count() or 1))) as ex:
    bad = []
    for r, e in ex.map(safe, sorted(scen, key=lambda s: s['group'] != 'ppp-long')):
        if e: bad.append(e); print('エラー', e, flush=True)
        else: print(f'{r[0]:24s} {r[1]:5d}行 {r[2]:6.1f}秒', flush=True)
if bad: sys.exit(f'{len(bad)}件のシナリオが失敗')
lines = []
for p in sorted(out.rglob('*')):
    if p.is_file() and p.name != 'SHA256SUMS': lines.append(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(out)}\n")
(out / 'SHA256SUMS').write_text(''.join(lines))
