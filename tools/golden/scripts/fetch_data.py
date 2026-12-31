#!/usr/bin/env python3
"""検証用データを取得し、SHA-256を照合して展開する。照合に合わないファイルは使わない。

使い方: python3 -I fetch_data.py <データの置き場所> <ビルド済みMALIBのルート> [--seed 取得済みのフォルダ]
  --seed: igs-testdata_2026-08-05.zipを展開したフォルダ。あれば通信せずに使う(照合は同じ)
"""
import concurrent.futures as cf, hashlib, json, os, pathlib, shutil, subprocess, sys, tarfile, time, urllib.request

HERE = pathlib.Path(__file__).resolve().parent.parent

def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''): h.update(b)
    return h.hexdigest()

def get(item, raw, seed):
    dst = raw / item['path']
    if dst.exists() and sha(dst) == item['sha256']: return f"済  {item['path']}"
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_name(dst.name + '.part')
    if seed and (seed / item['path']).exists():
        shutil.copyfile(seed / item['path'], tmp); how = '複写'
    else:
        for n in range(4):
            try:
                with urllib.request.urlopen(item['url'], timeout=60) as r, open(tmp, 'wb') as f: shutil.copyfileobj(r, f)
                break
            except OSError as e:
                if n == 3: raise SystemExit(f"取得に失敗: {item['url']}: {e}")
                time.sleep(2 ** (n + 1))
        how = '取得'
    got = sha(tmp)
    if got != item['sha256']:
        raise SystemExit(f"SHA-256が違います: {item['path']}\n  期待 {item['sha256']}\n  実際 {got}\n  取得元が更新された可能性があります。{tmp} を確認してください")
    os.replace(tmp, dst)
    return f"{how} {item['path']}"

def main():
    a = sys.argv[1:]; seed = None
    if '--seed' in a: i = a.index('--seed'); seed = pathlib.Path(a[i + 1]).resolve(); del a[i:i + 2]
    root, malib = (pathlib.Path(x).resolve() for x in a)
    src = json.loads((HERE / 'data/sources.json').read_text())
    raw = root / 'raw'; igs = root / 'igs'; igs.mkdir(parents=True, exist_ok=True)
    with cf.ThreadPoolExecutor(4) as ex:
        for m in ex.map(lambda i: get(i, raw, seed), src['download']): print(m)

    import hatanaka
    for i in src['download']:
        n = pathlib.Path(i['path']).name[:-3]; n = n[:-4] + '.rnx' if n.endswith('.crx') else n
        if not (igs / n).exists():
            (igs / (n + '.part')).write_bytes(hatanaka.decompress(raw / i['path'])); os.replace(igs / (n + '.part'), igs / n)
    # 1秒値は15分ごとの4本を1本にまとめる(観測種別の並びが途中で変わるため、単純な連結はできない)
    for s in ('STR1', 'STR2'):
        out = igs / f'{s}_1HZ_01H.rnx'
        if not out.exists():
            subprocess.run([sys.executable, '-I', str(HERE / 'scripts/merge_rnx.py'), str(out) + '.part',
                            *map(str, sorted(igs.glob(f'{s}00AUS_S_*_15M_01S_MO.rnx')))], check=True)
            os.replace(str(out) + '.part', out)

    # MALIB同梱データ
    mdir = root / 'malib'; mdir.mkdir(exist_ok=True)
    for b in src['malib_bundled']:
        arc = malib / b['archive']
        if sha(arc) != b['sha256']: raise SystemExit(f'SHA-256が違います: {arc}')
        done = mdir / ('.' + arc.name + '.done')
        if done.exists(): continue
        with tarfile.open(arc) as t:
            for m in t.getmembers():
                if m.isfile():
                    with t.extractfile(m) as f, open(mdir / pathlib.PurePosixPath(m.name).name, 'wb') as g: shutil.copyfileobj(f, g)
        done.touch()
    shutil.copyfile(malib / 'data/igs20_2423.atx', mdir / 'igs20_2423.atx')

    # RTCM3は配布されていないので、MALIBの符号化関数で作り、値を照合する
    rt = root / 'rtcm3'; rt.mkdir(exist_ok=True)
    todo = [n for n in src['derived'] if not (root / n).exists()]
    if todo:
        exe = root / 'rnx2rtcm3'; d = malib / 'app/consapp/rnx2rtkp/gcc'
        subprocess.run(['gcc', '-O2', '-w', f'-I{malib}/src', *'-DTRACE -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN -DNFREQ=10 -DNEXOBS=5'.split(),
                        str(HERE / 'csrc/rnx2rtcm3.c'), *(str(o) for o in sorted(d.glob('*.o')) if o.name not in ('rnx2rtkp.o', 'postpos.o')),
                        '-lm', '-lrt', '-o', str(exe)], check=True)
        for n in todo:
            st = pathlib.Path(n).name.split('_')[0]
            subprocess.run([str(exe), str(igs / f'{st}_R_20262170000_01D_30S_MO.rnx'), str(igs / 'BRDC00IGS_R_20262170000_01D_MN.rnx'), str(root / n), '1'], check=True)
    for n, h in src['derived'].items():
        if sha(root / n) != h: raise SystemExit(f'SHA-256が違います(作り直したRTCM3): {n}')
    print('検証用データの準備が完了:', root)

main()
