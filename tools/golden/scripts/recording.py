"""受信したデータの記録(本体と時刻タグ)を、切り出したり作ったりする。"""
import pathlib, struct


def read(path):
    """本体の (基準からのms, バイト列) の並びと、見出しを返す。時刻が戻るところ(次のファイルへの切り替え)で終わる。"""
    tag, data = pathlib.Path(f'{path}.tag').read_bytes(), pathlib.Path(path).read_bytes()
    out, pos, last = [], 0, -1
    for i in range((len(tag) - 76) // 8):
        tick, end = struct.unpack_from('<II', tag, 76 + 8 * i)
        if tick < last: break
        out.append((tick, data[pos:end])); pos, last = end, tick
    return tag[:76], out


def write(path, head, records):
    """同じ時刻の記録は、rtkrcv が1度に書いたものとして扱う。"""
    tag, body = bytearray(head), bytearray()
    for tick, b in records:
        body += b; tag += struct.pack('<II', tick, len(body))
    pathlib.Path(path).write_bytes(body); pathlib.Path(f'{path}.tag').write_bytes(tag)


def header(tick, gpst):
    """tick は計算機の時計(ms)、gpst は GPS 時刻(1970年からの秒)。"""
    return b'TIMETAG RTKLIB'.ljust(60, b'\0') + struct.pack('<IId', tick, int(gpst), gpst % 1)


def cut(head, records, start, length, gaps=()):
    """先頭から start 秒後の length 秒間を切り出し、切断していた期間 gaps(始まりと終わりの秒)を除く。"""
    def use(t): return start <= t < start + length and not any(a <= t < b for a, b in gaps)
    return head, [(t, b) for t, b in records if use(t / 1000)]


def rtcm3_epochs(data):
    """RTCM3 のデータを、1エポックの観測の終わりごとに区切る。(週内の秒, バイト列) を返す。"""
    out, i, begin, tow = [], 0, 0, None
    while i + 6 <= len(data):
        if data[i] != 0xD3: raise ValueError(f'RTCM3ではないデータ: {i}')
        n = (data[i + 1] & 3) << 8 | data[i + 2]
        v = int.from_bytes(data[i + 3:i + 11], 'big'); kind = v >> 52
        i += n + 6
        if 1071 <= kind <= 1077 or 1091 <= kind <= 1117: tow = (v >> 10 & 0x3FFFFFFF) / 1000  # GPS、Galileo、QZSS
        if 1071 <= kind <= 1137 and not v >> 9 & 1:  # このエポックの最後
            out.append((tow, data[begin:i])); begin = i
    return out
