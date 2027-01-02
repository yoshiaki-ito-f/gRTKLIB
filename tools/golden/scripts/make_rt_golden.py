#!/usr/bin/env python3
"""リアルタイム処理の正解データを作る。

使い方: python3 -I make_rt_golden.py <MALIBのルート> <データの置き場所> <出力先> [--only 名前の一部,...]
記録した順に MALIB の rtkrcv の計算を実行する(csrc/rtkrcv_replay.c)。入力も出力先に残し、Go 版の試験で同じものを使う。
出力: <出力先>/<シナリオ>/{run.conf,入力,入力.tag,out.pos,out.stat} と <出力先>/SHA256SUMS
"""
import concurrent.futures as cf, hashlib, os, pathlib, runpy, shutil, subprocess, sys

HERE = pathlib.Path(__file__).resolve().parent.parent
rec = type('rec', (), runpy.run_path(str(HERE / 'scripts/recording.py')))
a = sys.argv[1:]; only = ''
if '--only' in a: i = a.index('--only'); only = a[i + 1]; del a[i:i + 2]
malib, data, out = (pathlib.Path(x).resolve() for x in a)
DAY = 1785888000  # 2026/08/05 00:00:00
TOW = DAY - 315964800 - 2430 * 604800
ATX = 'igs20_2423.atx'

# 名前、設定、追加の設定、長さ(s)、入力(ファイル、遅れ(s)、切断していた期間(s))
L6E, L6D, TKSC = 'malib/PRN204L6QZS_20260805000000.l6', 'malib/PRN201L6QZS_20260805000000.l6', 'malib/TKSC_20260805000000.bnx'
SCENARIOS = [
    # 30秒前から始まる記録なので、始めの30秒は L6 が届かない
    ('pppar-l6', 'rt_pppar.conf', [], 1230, [(TKSC, 0, ()), (L6E, 0, ()), (L6D, 0, ())]),
    # 補正の切断(3分)と、受信機の切断(1分)
    ('pppar-gap', 'rt_pppar.conf', [], 1230, [(TKSC, 0, ((900, 960),)), (L6E, 0, ((500, 680),)), (L6D, 0, ())]),
    ('rtk-1hz', 'rt_rtk.conf', [], 900, [('igs/STR2_1HZ_01H.rnx', 0.2, ()), ('igs/STR1_1HZ_01H.rnx', 1.3, ())]),
    ('rtk-gap', 'rt_rtk.conf', ['pos2-armode=fix-and-hold', 'pos2-maxage=10', 'out-outsingle=on'], 900,
     [('igs/STR2_1HZ_01H.rnx', 0.2, ((500, 560),)), ('igs/STR1_1HZ_01H.rnx', 0.7, ((200, 260),))]),
    ('dgps-average', 'rt_rtk.conf', ['pos1-posmode=dgps', 'ant2-postype=single', 'ant2-maxaveep=100'], 300,
     [('igs/STR2_1HZ_01H.rnx', 0.2, ()), ('igs/STR1_1HZ_01H.rnx', 0.1, ())]),
    ('movingbase', 'rt_rtk.conf', ['pos1-posmode=movingbase', 'out-solformat=enu'], 300,
     [('igs/STR2_1HZ_01H.rnx', 0.2, ()), ('igs/STR1_1HZ_01H.rnx', 0.1, ())]),
    ('single', 'rt_rtk.conf', ['pos1-posmode=single', 'pos1-frequency=l1', 'inpstr2-type=off'], 300, [('igs/STR2_1HZ_01H.rnx', 0.2, ())]),
]


def make_input(d, work, i, file, delay, gaps, length):
    """入力の i 番目の記録を作り、そのファイル名を返す。"""
    src = data / file
    name = f'in{i + 1}{src.suffix}' if src.suffix != '.rnx' else f'in{i + 1}.rtcm3'
    if src.suffix != '.rnx':
        rec.write(d / name, *rec.cut(*rec.read(src), 0, length, gaps)); return name
    tmp = work / f'{src.stem}-{length}.rtcm3'
    if not tmp.exists():
        part = work / f'{d.name}-{i}.rtcm3'
        subprocess.run([str(data / 'rnx2rtcm3'), str(src), str(data / 'igs/BRDC00IGS_R_20262170000_01D_MN.rnx'), str(part), str(length / 3600)], check=True, capture_output=True)
        part.replace(tmp)
    r = [(round((tow - TOW + delay) * 1000), b) for tow, b in rec.rtcm3_epochs(tmp.read_bytes())]
    rec.write(d / name, *rec.cut(rec.header(1000000, DAY), r, 0, length + 5, gaps))
    return name


def run(s):
    name, conf, extra, length, inputs = s
    d = out / name; shutil.rmtree(d, ignore_errors=True); d.mkdir(parents=True)
    work = out.parent / 'rt-tmp'; work.mkdir(exist_ok=True)
    text = (HERE / 'scenarios' / conf).read_text() + '\n# シナリオの追加分\n' + ''.join(x + '\n' for x in extra)
    for i, (f, delay, gaps) in enumerate(inputs): text += f'inpstr{i + 1}-path={make_input(d, work, i, f, delay, gaps, length)}::T\n'
    text += 'outstr1-path=out.pos\noutstr2-path=out.stat\n'
    (d / 'run.conf').write_text(text)
    env = {'PATH': os.environ['PATH'], 'LC_ALL': 'C', 'TZ': 'UTC', 'GLIBC_TUNABLES': 'glibc.cpu.hwcaps=-AVX2,-FMA,-FMA4'}
    (d / ATX).symlink_to(data / 'malib' / ATX)
    r = subprocess.run([str(out.parent / 'rtkrcv_replay'), 'run.conf'], cwd=d, env=env, capture_output=True, text=True)
    (d / ATX).unlink()
    if r.returncode: return name, f'失敗 {r.stderr[-300:]}'
    rows = [l for l in (d / 'out.pos').read_text().splitlines() if l and l[0] != '%']
    return name, len(rows)


if only: SCENARIOS = [s for s in SCENARIOS if any(k in s[0] for k in only.split(','))]
out.mkdir(parents=True, exist_ok=True)
subprocess.run([str(HERE / 'scripts/build_replay.sh'), str(malib), str(out.parent / 'rtkrcv_replay')], check=True)
bad = 0
with cf.ThreadPoolExecutor(min(2, os.cpu_count() or 1)) as ex:  # 1つで約2.5 GBのメモリーを使う
    for name, n in ex.map(run, SCENARIOS):
        print(f'{name:16s} {n}', flush=True); bad += not isinstance(n, int) or n == 0
if bad: sys.exit(f'{bad}件のシナリオが失敗')
lines = [f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(out)}\n' for p in sorted(out.rglob('*')) if p.is_file() and p.name != 'SHA256SUMS']
(out / 'SHA256SUMS').write_text(''.join(lines))
