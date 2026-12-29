# =====================================================================
# 把 Swerve_pac 的 CAD 組立檔轉成開機動畫用的 web/boot.bin.gz（只有 CAD 改過才要重跑）
#
#   python cad2boot.py            用預設的 Swerve_pac/swerve v3.iam
#   python cad2boot.py 別的.iam
#
# 不用裝 Inventor：.iam 裡面有一份 Inventor 自己存的顯示用網格（CacheGraphics），這裡只是把它挑出來、減面。
# ! 組立檔要用 Inventor 存過檔（有顯示快取）才讀得到；零件的編號（kRoles 的 key）換一份組立檔就會不一樣
#
# 分區：
#   1. 每個零件怎麼動
#   2. 讀 .iam：OLE 容器 → 顯示快取 → 節點
#   3. 減面
#   4. 寫 boot.bin.gz
# =====================================================================
import array, bz2, gzip, json, math, re, struct, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAD = HERE / '../../../../Swerve_pac/swerve v3.iam'
CELL_CM = {'fix': 0.24}   # 單位 cm：這個大小以內的頂點併成一個；越大檔案越小、越粗糙。不動的零件比較不顯眼
MOVING_CELL_CM = 0.15     # 單位 cm：會動的零件（齒輪、輪子）

# =====================================================================
# 1. 每個零件怎麼動
# =====================================================================
# 四個模組一模一樣，只差轉 90°，所以只存一組。key = 其中一個模組在組立檔裡的零件編號
# 值 = (名稱, 怎麼動)：fix 不動、motor 馬達軸、drive 中心軸、servo 轉向伺服、steer 跟模組轉向、idler 轉向＋自轉的那根軸、roll 輪子
kRoles = {
    '5': ('大軸承', 'fix'), '64': ('邊牆', 'fix'), '44': ('轉向伺服', 'fix'), '48': ('馬達', 'fix'), '55': ('馬達增高架', 'fix'), '73': ('皮帶輪蓋板', 'fix'),
    '19': ('16T', 'drive'), '31': ('24T 皮帶輪', 'drive'), '47': ('中心軸', 'drive'), '30': ('12T 皮帶輪', 'motor'),
    '45': ('伺服盤', 'servo'), '46': ('18T', 'servo'),
    '21': ('45T', 'steer'), '22': ('45T 上盤', 'steer'), '9': ('輪架', 'steer'), '35': ('輪架', 'steer'), '24': ('傳動軸', 'idler'),
    '20': ('32T', 'idler'), '6': ('小傘齒輪', 'idler'),
    '49': ('輪子', 'roll'), '50': ('輪轂', 'roll'), '57': ('輪軸', 'roll'), '54': ('墊片', 'roll'),
}
kChassis = {'28': '上板', '62': '下板', '179': 'Control Hub', '180': '電池座', '181': '電池'}
kThinCm = 0.7         # 單位 cm：第二長的邊比這個短 = 螺絲、排針，看不到，不要


# =====================================================================
# 2. 讀 .iam
# =====================================================================
def ole_stream(path, wanted):
    """OLE 複合檔（微軟公開的格式）裡的一個大檔案"""
    data = path.read_bytes()
    assert data[:8] == bytes.fromhex('d0cf11e0a1b11ae1'), f'{path} 不是 Inventor 的檔案'
    size, end = 1 << struct.unpack_from('<H', data, 30)[0], 0xfffffffa
    sector = lambda i: data[(i + 1) * size:(i + 2) * size]
    numbers = lambda raw: struct.unpack(f'<{len(raw) // 4}I', raw)
    tables, more = list(struct.unpack_from('<109I', data, 76)), struct.unpack_from('<I', data, 68)[0]
    while more < end:
        *extra, more = numbers(sector(more))
        tables += extra
    fat = [n for t in tables if t < end for n in numbers(sector(t))]

    def chain(i):
        parts = []
        while i < end:
            parts.append(sector(i))
            i = fat[i]
        return b''.join(parts)

    folder = chain(struct.unpack_from('<I', data, 48)[0])
    entries = []
    for i in range(0, len(folder), 128):
        name = folder[i:i + max(0, struct.unpack_from('<H', folder, i + 64)[0] - 2)].decode('utf-16le')
        entries.append((name, folder[i + 66], *struct.unpack_from('<IIII', folder, i + 68)[:3], *struct.unpack_from('<IQ', folder, i + 116)))
    stack = [(entries[0][4], '')]
    while stack:
        i, where = stack.pop()
        if i == 0xffffffff: continue
        name, kind, left, right, child, start, length = entries[i]
        stack += [(left, where), (right, where)]
        if kind != 2: stack.append((child, f'{where}{name}/'))
        elif where + name == wanted: return chain(start)[:length]
    raise SystemExit(f'{path.name} 裡沒有顯示快取：用 Inventor 打開、存檔一次再試')


def cached_scene(path):
    """顯示快取：一串 [名稱長度][名稱][內容長度][內容]"""
    raw, files, at = bz2.decompress(ole_stream(path, 'CacheGraphics/OGSCache/OGS/DefaultScene/streams')), {}, 0
    while at < len(raw):
        n = struct.unpack_from('<I', raw, at)[0]
        name = raw[at + 4:at + 4 + n].decode('utf-16le')
        length = struct.unpack_from('<Q', raw, at + 4 + n)[0]
        at += 12 + n + length
        files[name] = raw[at - length:at]
    return files['world'], files['stream_mesh_000']


def tokens(world):
    """場景是一串 UTF-16 的標記，標記中間夾著數字；同一個網格、材質第二次出現時只寫代號"""
    word, out, at, gap = re.compile(rb'(?:[\x20-\x7e]\x00)+'), [], 0, 0
    while at < len(world) - 4:
        n = struct.unpack_from('<I', world, at)[0]
        if 1 <= n <= 120 and word.fullmatch(world, at + 4, at + 4 + 2 * n) and at + 4 + 2 * n <= len(world):
            if at > gap: out.append(world[gap:at])
            out.append(world[at + 4:at + 4 + 2 * n].decode('utf-16le'))
            at = gap = at + 4 + 2 * n
        else:
            at += 1
    return out + [world[gap:]]


def read_bodies(path):
    """→ [{label, faces: [(矩陣, 網格, 顏色)], edges: [(矩陣, 網格)]}]，網格 = (每個頂點幾個數字, 頂點, 索引)"""
    world, buffers = cached_scene(path)
    list_, bodies, meshes, colors, kind = tokens(world), [], {}, {}, None
    for i, word in enumerate(list_):
        if isinstance(word, bytes): continue
        if word == 'OGSInventorRenderNode': bodies.append({'label': None, 'faces': [], 'edges': []})
        elif word in ('InvLODFacesStart', 'InvLODEdgesStart'): kind = 'faces' if 'Faces' in word else 'edges'
        elif bodies and bodies[-1]['label'] is None and re.fullmatch(r'\d+(:\d+)*', word): bodies[-1]['label'] = word
        elif word == 'OGSBridge::SubRenderNode': matrix = struct.unpack_from('<16f', list_[i + 2], 1)
        elif word == 'SimpleMesh':
            mesh = list_[i + 1]
            if kind == 'edges': bodies[-1]['edges'].append((matrix, mesh))
            if len(list_[i + 2]) == 25: box = struct.unpack_from('<6f', list_[i + 2])
        elif word == 'VertexBuffer':
            where = next(t for t in list_[i + 1:i + 8] if isinstance(t, bytes) and len(t) == 21)
            start, length = struct.unpack_from('<II', where, 8)
            points = array.array('f', buffers[start:start + length])
        elif word == 'AIndexBuffer':
            start, length = struct.unpack_from('<II', list_[i + 2], 5)
            meshes[mesh] = (stride_of(points, box), points, array.array('H', buffers[start:start + length]))
        elif word == 'AdvancedMaterialEffectInstance' and kind == 'faces':
            material = list_[i + 1]
            bodies[-1]['faces'].append((matrix, mesh, material))
        elif word == 'DiffuseColor' and kind == 'faces': colors.setdefault(material, struct.unpack_from('<3f', list_[i + 1], 8))
    for body in bodies:
        body['faces'] = [(m, meshes[q], colors[c]) for m, q, c in body['faces']]
        body['edges'] = [(m, meshes[q]) for m, q in body['edges']]
    return [b for b in bodies if b['faces']]


def stride_of(points, box):
    """一個頂點幾個數字：8 = 位置、法線、貼圖，14 = 再加凹凸貼圖，3 = 只有位置（邊線）；檔案記的外框對得上的就是；0 = 都不是"""
    fits = lambda n: len(points) % n == 0 and all(abs(f(points[a::n]) - box[a + 3 * k]) < 1e-3 for a in range(3) for k, f in enumerate((min, max)))
    return next((n for n in (8, 14, 3) if fits(n)), 0)


def center_and_size(body):
    lo, hi = [1e9] * 3, [-1e9] * 3
    for _, (stride, points, _), _ in body['faces']:
        for a in range(3):
            lo[a], hi[a] = min(lo[a], min(points[a::stride])), max(hi[a], max(points[a::stride]))
    return move(body['faces'][0][0], [(l + h) / 2 for l, h in zip(lo, hi)]), sorted(h - l for l, h in zip(lo, hi))


def move(m, p, w=1):
    return [m[a] * p[0] + m[4 + a] * p[1] + m[8 + a] * p[2] + w * m[12 + a] for a in range(3)]


# =====================================================================
# 3. 減面
# =====================================================================
class Part:
    """同一個零件的所有面與邊線；靠得很近、朝向也差不多的頂點併成一個"""

    def __init__(self, name, how, origin, turn_rad=0.0):
        self.info, self.origin, self.cell = {'name': name, 'how': how}, origin, CELL_CM.get(how, MOVING_CELL_CM)
        self.cos, self.sin = math.cos(turn_rad), math.sin(turn_rad)
        self.found, self.at, self.vertices, self.triangles, self.lines, self.seen = {}, {}, [], [], [], set()

    def place(self, m, p, w=1):
        """CAD 是倒著放的（+y 朝下）：換成 [左, 上, 前]，原點 = 模組的轉向軸"""
        x, y, z = move(m, p, w)
        if w: x, y, z = x - self.origin[0], y - self.origin[1], z - self.origin[2]
        return self.cos * x + self.sin * z, -y, self.sin * x - self.cos * z

    def cell_of(self, p):
        return tuple(math.floor(v / self.cell + 0.5) for v in p)

    def vertex(self, p, normal, rgb):
        cell = self.cell_of(p)
        key = cell, tuple(round(v * 1.5) for v in normal), rgb
        if key not in self.found:
            self.found[key] = len(self.vertices)
            self.at.setdefault(cell, len(self.vertices))
            self.vertices.append((p, normal, rgb))
        return self.found[key], cell

    def add(self, body):
        for m, (stride, points, index), color in body['faces']:
            rgb = tuple(round(255 * c) for c in color)
            corners = [self.vertex(self.place(m, points[i:i + 3]), self.place(m, points[i + 3:i + 6], 0), rgb) for i in range(0, len(points), stride)]
            for i in range(0, len(index) - 2, 3):
                self.keep(self.triangles, [corners[index[i + k]] for k in range(3)])
        for m, (stride, points, index) in body['edges']:
            if stride != 3: continue        # 快取裡混了幾條不是邊線的東西
            cells = [self.cell_of(self.place(m, points[i:i + 3])) for i in range(0, len(points), stride)]
            corners = [(self.at.get(cell), cell) for cell in cells]     # 邊線的端點就在面的頂點上，不用另外存
            for i in range(0, len(index) - 1, 2):
                self.keep(self.lines, [corners[index[i]], corners[index[i + 1]]])

    def keep(self, target, corners):
        cells = frozenset(cell for _, cell in corners)
        if len(cells) == len(corners) and cells not in self.seen and all(i is not None for i, _ in corners):
            self.seen.add(cells)
            target += [i for i, _ in corners]


# =====================================================================
# 4. 寫 boot.bin.gz
# =====================================================================
def main():
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else CAD
    bodies = [(b['label'].split(':')[0], b, *center_and_size(b)) for b in read_bodies(path)]
    missing = [k for k in (*kRoles, *kChassis) if k not in {b[0] for b in bodies}]
    if missing: raise SystemExit(f'組立檔裡找不到這些零件編號：{missing}，請更新 kRoles、kChassis（boot.bin.gz 沒有動）')
    # 4-1 模組的轉向軸 = 45T 的中心；車子中心 = 上板的中心
    by_label = lambda label: next(c for l, _, c, _ in bodies if l == label)
    axis, wheel = by_label('21'), by_label('49')
    plate = by_label('28')
    middle = [plate[0], 0, plate[2]]
    parts = {}
    # 4-2 輪軸在 CAD 裡的方向：steer 類的零件先轉正，輪子朝前 = 轉向 0°
    hub = by_label('57')
    turn_rad = math.atan2(hub[2] - axis[2], hub[0] - axis[0])
    for label, body, center, size in bodies:
        if size[1] < kThinCm: continue
        if label in kChassis:
            key = kChassis[label]
            parts.setdefault(key, Part(key, 'fix', middle)).add(body)
        elif kRoles.get(label):
            name, how = kRoles[label]
            if label == '6' and abs(center[1] - wheel[1]) < 0.5: name, how = '大傘齒輪', 'roll'
            if label == '48' and size[2] > 3 and size[1] < 1: how, name = 'motor', '馬達軸'
            turned = turn_rad if how in ('steer', 'roll', 'idler') else 0
            part = parts.setdefault((name, how), Part(name, how, [axis[0], 0, axis[2]], turned))
            part.info['module'] = 1
            part.add(body)
    # 4-3 gzip 裡面：[JSON 長度][JSON][頂點 16 bytes 一個][索引]
    header, vertices, index = [], bytearray(), array.array('H')
    for part in parts.values():
        used = {old: new for new, old in enumerate(dict.fromkeys(part.triangles + part.lines))}   # 併掉的頂點不用存
        part.vertices = [part.vertices[i] for i in used]
        part.triangles, part.lines = [used[i] for i in part.triangles], [used[i] for i in part.lines]
        assert len(part.vertices) < 65536, '頂點太多，把 CELL_CM 調大'
        spots = [p for p, _, _ in part.vertices]
        box = [[round(f(p[a] for p in spots), 3) for a in range(3)] for f in (min, max)]
        header.append({**part.info, 'box': box, 'vertex': len(vertices), 'count': len(part.vertices),
                       'face': [2 * len(index), len(part.triangles)], 'line': [2 * (len(index) + len(part.triangles)), len(part.lines)]})
        for p, normal, rgb in part.vertices:
            vertices += struct.pack('<3hx x3bx3Bx'.replace(' ', ''), *(round(v * 1000) for v in p), *(max(-127, min(127, round(v * 127))) for v in normal), *rgb)
        index.extend(part.triangles + part.lines)
    wheels = [axis[0] - middle[0], -(axis[2] - middle[2])]
    text = json.dumps({'module': wheels, 'wheelHeight': -wheel[1], 'parts': header}, ensure_ascii=False).encode()
    text += b' ' * (-(len(text) + 4) % 4)
    out = HERE / 'web/boot.bin.gz'
    out.write_bytes(gzip.compress(struct.pack('<I', len(text)) + text + vertices + index.tobytes(), mtime=0))
    for part in header: print(f"{part['name']:<12}{part['how']:<7}{part['count']:>7} 點{part['face'][1] // 3:>7} 面{part['line'][1] // 2:>6} 線  {part['box']}")
    print(f'{out.name}：{out.stat().st_size / 1024:.0f} KB，{sum(p["face"][1] for p in header) // 3} 面')


if __name__ == '__main__':
    main()
