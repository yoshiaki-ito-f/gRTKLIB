#!/usr/bin/env python3
"""設定242件の対応表 options/options.json と options/options.csv を、MALIBの実物から作る。

使い方: gen_options.py <MALIBのルート(ビルド済み)> <作業用フォルダ> <出力フォルダ>
"""
import csv, json, pathlib, re, subprocess, sys

malib, work, out = (pathlib.Path(p).resolve() for p in sys.argv[1:4])
here = pathlib.Path(__file__).resolve().parent
work.mkdir(parents=True, exist_ok=True); out.mkdir(parents=True, exist_ok=True)
gcc_dir = malib / 'app/consapp/rtkrcv/gcc'
DEFS = ('-DTRACE -DENAGLO -DENAGAL -DENAQZS -DENACMP -DENAIRN -DNFREQ=10 -DNEXOBS=5 '
        '-DPROGNAME="rtkrcv" -DSVR_REUSEADDR').split()

def build_run(src, exe, skip):
    objs = [str(o) for o in sorted(gcc_dir.glob('*.o')) if o.name not in skip]
    subprocess.run(['gcc', '-O1', '-w', '-mcmodel=large', f'-I{malib}/src', f'-I{malib}/app/consapp/rtkrcv',
                    *DEFS, str(src), *objs, '-lm', '-lrt', '-lpthread', '-o', str(exe)], check=True)
    return subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout

# 1. ソースの表から、格納先の式を取る
exprs = {}
for path, table in ((malib / 'app/consapp/rtkrcv/rtkrcv.c', 'rcvopts'), (malib / 'src/options.c', 'sysopts')):
    s = path.read_text(); s = s[s.index(f'opt_t {table}[]={{'):]; s = s[:s.index('{"",0,NULL,""}')]
    for m in re.finditer(r'\{"([^"]+)",\s*(\d),\s*\(void \*\)\s*&?\s*([^"{}]+?)\s*,\s*(?:"|[A-Z])', s):
        exprs[m[1]] = re.sub(r'\s+', '', m[3])

# 2. 既定値、列挙の説明、不正値への反応を実物で調べる
dump = build_run(here.parent / 'csrc/dump_options.c', work / 'dump_options', {'rtkrcv.o'})

# 3. 格納先の実際の型と大きさをコンパイラに答えさせる
opt2 = (malib / 'src/options.c').read_text()
(work / 'options_renamed.c').write_text(re.sub(r'\bchop\(', 'chop_options(', opt2))
lines = ['#define main rtkrcv_main', '#include "rtkrcv.c"', '#undef main', f'#include "{work}/options_renamed.c"',
         '#define T(x) _Generic((x),int:"int",double:"double",char*:"string",default:"other")', 'int main(void){']
lines += [f'printf("{n}\\t%s\\t%zu\\n",T({e}),sizeof({e}));' for n, e in exprs.items() if e != 'NULL']
(work / 'types.c').write_text('\n'.join(lines + ['return 0;}', '']))
ctype = {n: (t, int(z)) for n, t, z in
         (l.split('\t') for l in build_run(work / 'types.c', work / 'types', {'rtkrcv.o', 'options.o'}).splitlines())}

# ---- 人が決めた情報(設計書3、8、10章とソースの確認による) ----
LATER = {n: 'INS統合(後続)' for n in '''pos1-drint pos2-insint pos2-insreset pos2-maxdist stats-stdatt stats-stdvel
 stats-stdpos stats-stdaccb stats-stdgyrob stats-prnaccn stats-prngyron stats-prnaccb stats-prngyrob
 ant1-antimux ant1-antimuy ant1-antimuz ant1-rotimux ant1-rotimuy ant1-rotimuz misc-maxdrtr'''.split()}
LATER['misc-sbasatsel'] = 'SBAS(後続)'
LATER_VALUES = {'pos1-dynamics': {'ins'}, 'pos1-ionoopt': {'sbas'}, 'pos1-tropopt': {'sbas'}, 'pos1-sateph': {'brdc+sbas'}}
for i in '1234':
    LATER_VALUES[f'inpstr{i}-type'] = LATER_VALUES[f'logstr{i}-type'] = {'ftp', 'http', 'udpsvr', 'udpcli'}
    LATER_VALUES[f'inpstr{i}-format'] = {'rtcm2', 'ubx', 'sbf'}
LATER_VALUES['outstr1-type'] = LATER_VALUES['outstr2-type'] = {'ftp', 'http', 'udpsvr', 'udpcli'}
UNSUPPORTED = {f'inpstr{i}-format': {'oem4', 'oem3', 'ss2', 'hemis', 'skytraq', 'javad', 'nvs', 'rt17'} for i in '1234'}
UNUSED = {'stats-stdclko': 'v1.3.0では読み込むだけで、計算に使われない',
          'file-elmaskfile': 'v1.3.0では読み込むだけで、使われない',
          'file-solstatfile': 'v1.3.0では読み込むだけで、使われない'}
NOTES = {
 'pos2-maxbiasdt': '【不具合】MALIBの表は整数、格納先はdouble。600と書いても約3e-321秒になり、事実上つねに0として働く。Go版は実数の秒として読む。正解データでは既定の0から変えない',
 'pos2-maskobj': '【不具合】格納先が4バイトで長さを調べない。8文字以上で隣のpos1-snrwthresを壊す(4〜7文字は構造体のすき間に収まる)。使える文字はS、T、V、X。Go版は最大4文字とし、それ以外の文字は警告する',
 'pos1-navsys': 'ビット和の10進数で書く。0にするとrnx2rtkpは5(gps+glo)に置き換える',
 'pos2-arsys': 'ビット和の10進数で書く',
 'console-solflag': 'ビット和の10進数で書く(1:std、2:age/ratio/ns)',
 'pos1-exclsats': '空白区切りの衛星番号。先頭が+なら強制使用。読めない番号はMALIBでは黙って飛ばす',
 'out-fieldsep': '空なら空白1個、\\t(2文字)ならタブ。書き出すと既定値は空白1個になる',
 'ant1-postype': 'llhとxyzはどちらも座標を直接与える指定。保存時は必ずllhに変換される',
 'ant2-postype': 'llhとxyzはどちらも座標を直接与える指定。保存時は必ずllhに変換される。省略するとllhの0,0,0になり、基準局が赤道上の点になる',
 'pos1-posopt3': 'v1.3.0では、onとpreciseの計算が同じになる(どちらも引数2で呼ぶ)',
}
for i in ('1', '2'):
    for k in '12':
        NOTES[f'ant{i}-pos{k}'] = 'postype=llhなら度、xyzならm'
    NOTES[f'ant{i}-pos3'] = 'どちらのpostypeでもm'
for i in ('L1', 'L2', 'L5'):
    NOTES[f'pos1-snrmask_{i}'] = 'コンマ区切りの9個(仰角5、15、…、85度、dB-Hz)。足りない分は0。項目名のL2とL5は、周波数番号の2番目と3番目を指す'
for i in ('gps', 'glo', 'gal', 'qzs', 'bds'):
    NOTES[f'pos1-snrwthres_{i}'] = '「信号=値,値,…」の形で、信号ごとに1行ずつ書く。最大17個(仰角5〜85度、5度刻み、dB-Hz)、足りない分は0。後の行が同じ信号を上書きする。【不具合】MALIBは保存時に失う'
for i in '1234':
    NOTES[f'inpstr{i}-ssr'] = '【不具合】MALIBはoffをsub(1)と読む。Go版はoff(-1)とする'
for n in ('pos2-siggpsIIR-M', 'pos2-siggpsIIF', 'pos2-siggpsIIIA'):
    NOTES[n] = '【不具合】MALIBはL1C/A-L2をL1C/A-L2P(0)と読む。Go版は3とする。番号の3は正しく読まれる'
UNITS = {'pos1-drint': 's', 'pos2-tint': 's', 'pos1-snrwmargin': 'dB-Hz'}
SECT = {'pos1': '測位の基本', 'pos2': 'アンビギュイティと信号', 'out': '解の出力', 'stats': '誤差と雑音', 'ant1': 'ローバー',
        'ant2': '基準局', 'misc': 'その他', 'file': 'ファイル', 'console': 'コンソール', 'inpstr': '入力', 'outstr': '出力', 'logstr': '記録'}
# -kを付けないrnx2rtkpだけの既定値(rnx2rtkp.cのmain)
NOCONF = {'pos1-posmode': 'kinematic', 'pos1-navsys': '5', 'out-timeform': 'tow', 'ant2-postype': 'single', 'file-tracefile': 'rnx2rtkp.trace'}

KIND = {0: 'int', 1: 'float', 2: 'string', 3: 'enum', 4: 'snr_table'}
rows, probes, dup = [], {}, []
for l in dump.splitlines():
    f = l.split('\t')
    if f[0] == 'O':
        _, table, idx, name, fmt, comment, dflt = f
        fmt = int(fmt); rows.append((table, int(idx), name, fmt, comment, dflt))
    elif f[0] == 'P':
        probes.setdefault(f[1], {})[f[2]] = {'accepted': f[4] == '1', 'value': f[6]}
    elif f[0] == 'S': dup.append(f[1:])
assert len(rows) == 242 and not dup, (len(rows), dup)

opts = []
for table, idx, name, fmt, comment, dflt in rows:
    sec = re.match(r'[a-z]+\d?', name)[0]
    sec = sec if sec in SECT else re.sub(r'\d$', '', sec)
    o = dict(name=name, command='rtkrcv' if table == 'rcvopts' else 'both', section=SECT[sec], kind=KIND[fmt],
             order=idx, default=dflt, unit='')
    ct, size = ctype.get(name, ('', 0))
    if fmt == 3:
        o['enum'] = []
        for e in comment.split(','):
            num, label = e.split(':', 1)
            v = dict(value=int(num), name=label)
            v['scope'] = 'later' if label in LATER_VALUES.get(name, ()) else 'unsupported' if label in UNSUPPORTED.get(name, ()) else 'required'
            o['enum'].append(v)
        o['default_value'] = next(v['value'] for v in o['enum'] if v['name'] == dflt)
    elif name in ('pos1-navsys', 'pos2-arsys', 'console-solflag'):
        c = comment.split(',')[-1]
        o['kind'] = 'bitmask'
        o['bits'] = [dict(value=int(a), name=b) for a, b in (x.split(':') for x in c.split('+'))]
    else:
        o['unit'] = '' if comment in ('', 'prn ...', '0:all') else comment
    if fmt == 2:
        o['max_bytes'] = size - 1 if size else 0
    for k, u in UNITS.items():
        if name.startswith(k): o['unit'] = u
    if name in NOCONF: o['default_rnx2rtkp_no_k'] = NOCONF[name]
    o['scope'] = 'later' if name in LATER else 'required'
    note = [NOTES.get(name, ''), LATER.get(name, ''), UNUSED.get(name, '')]
    o['repeatable'] = fmt == 4
    o['malib_unused'] = name in UNUSED
    o['malib_bug'] = '【不具合】' in note[0]
    o['c_target'] = re.sub(r'_(\.|$|(?=\[))', r'\1', exprs[name]) if exprs[name] != 'NULL' else 'prcopt.snrwthres'
    o['c_type'] = ct
    o['note'] = '。'.join(x for x in note if x)
    if name in probes:
        o['malib_invalid'] = {k: (v['value'] if v['accepted'] else None) for k, v in probes[name].items()}
    opts.append(o)

mism = [o['name'] for o in opts if (o['kind'], o['c_type']) in (('int', 'double'), ('float', 'int'), ('enum', 'double'), ('bitmask', 'double'))]
assert mism == ['pos2-maxbiasdt'], mism

doc = dict(schema=1, source='MALIB v1.3.0 f543fd8ea6d0becb566453b3e78b8cacd825ccca',
           description='項目の意味と規則はoptions/README.mdを参照。malib_invalidは、不正な入力をMALIBに与えたときの結果(nullは拒否して元の値を保つ)',
           options=opts)
(out / 'options.json').write_text(json.dumps(doc, ensure_ascii=False, indent=1) + '\n')
with open(out / 'options.csv', 'w', newline='', encoding='utf-8-sig') as f:
    w = csv.writer(f, lineterminator='\n')
    w.writerow('No 項目名 コマンド 分類 型 既定値 単位 列挙値またはビット 最大バイト数 範囲 MALIBの不具合 MALIBで未使用 Cの格納先 備考'.split())
    for i, o in enumerate(opts, 1):
        e = ', '.join(f"{v['value']}:{v['name']}" + {'later': '(後続)', 'unsupported': '(対象外)'}.get(v.get('scope'), '')
                      for v in o.get('enum', o.get('bits', [])))
        w.writerow([i, o['name'], {'both': '共通', 'rtkrcv': 'rtkrcv'}[o['command']], o['section'], o['kind'], o['default'], o['unit'], e,
                    o.get('max_bytes', ''), {'later': '後続', 'required': '必須'}[o['scope']], 'あり' if o['malib_bug'] else '',
                    'はい' if o['malib_unused'] else '', o['c_target'], o['note']])
print(len(opts), 'options;', {k: sum(o['kind'] == k for o in opts) for k in ('int', 'float', 'string', 'enum', 'bitmask', 'snr_table')},
      'bugs', sum(o['malib_bug'] for o in opts))
