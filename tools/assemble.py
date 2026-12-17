"""AC3D(.ac) -> 合并 STL 装配器（FlightGear FGMEMBERS/A320-family，只取外表面件）

输出坐标系：FlightGear 机体坐标 —— +X 机头, +Y 右, +Z 上, 单位米。
装配关系取自仓库 XML：
  XMLs/A320.xml              root  (-18.8499, 0, 1.7005004)
  XMLs/Wings/a320.wings.xml  wings (15.28, 0, -1.06019)；两台发动机 (-1.38, ∓5.755, -1.0170087)
                             heading ±1°
  Engines/XMLs/a320.engine.cfm.xml  pitch 2.2°（发动机整体上仰）
  Engines/XMLs/a320.cfm.xml        核心机 cfm56.ac +x 0.941
  Engines/XMLs/a320.pylon.cfm.*.xml 吊挂，无额外偏移（左右两个文件）
"""
import os, struct, math

HERE = os.path.dirname(os.path.abspath(__file__))
AC_DIR = os.path.join(HERE, 'ac')
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mat_vec(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def rot_y(deg):
    """pitch：正角度=机头上仰（+X 转向 +Z）"""
    t = math.radians(-deg)
    c, s = math.cos(t), math.sin(t)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def ac2fg(p):
    """AC3D 文件坐标 (X右 Y上 Z前) -> FlightGear 机体坐标 (X前 Y右 Z上)"""
    return (p[0], -p[2], p[1])


class AcParser:
    def __init__(self, path):
        self.lines = [l.strip() for l in open(path, encoding='utf-8', errors='ignore')]
        self.n = len(self.lines)
        self.tris = []        # AC3D 坐标下的三角面
        self.tags = []        # 每个三角面所属对象名（与 tris 一一对应）
        self.objects = []

    def parse(self):
        i = 0
        while i < self.n:
            if self.lines[i].startswith('OBJECT'):
                i = self._block(i, IDENT, (0.0, 0.0, 0.0))
            else:
                i += 1
        return self

    def _block(self, i, T, t):
        kind = self.lines[i].split()[1] if len(self.lines[i].split()) > 1 else '?'
        i += 1
        name = ''
        loc = (0.0, 0.0, 0.0)
        rot = IDENT
        verts, local_tris, kids = [], [], 0
        while i < self.n:
            p = self.lines[i].split()
            if not p:
                i += 1
                continue
            k = p[0]
            if k == 'name':
                name = self.lines[i][5:].strip().strip('"')
                i += 1
            elif k == 'loc':
                loc = tuple(float(x) for x in p[1:4])
                i += 1
            elif k == 'rot':
                v = [float(x) for x in p[1:10]]
                rot = (tuple(v[0:3]), tuple(v[3:6]), tuple(v[6:9]))
                i += 1
            elif k == 'numvert':
                cnt = int(p[1])
                verts = [tuple(float(x) for x in self.lines[i + 1 + j].split()[:3]) for j in range(cnt)]
                i += cnt + 1
            elif k == 'numsurf':
                cnt = int(p[1])
                i += 1
                for _ in range(cnt):
                    while i < self.n and not self.lines[i].startswith('SURF'):
                        i += 1
                    i += 1
                    while i < self.n:
                        c = self.lines[i].split()
                        if c and c[0] == 'refs':
                            m = int(c[1])
                            idx = [int(self.lines[i + 1 + j].split()[0]) for j in range(m)]
                            local_tris.append(idx)
                            i += m + 1
                            break
                        i += 1
            elif k == 'kids':
                kids = int(p[1])
                i += 1
                break
            else:
                i += 1

        world = []
        for v in verts:
            q = mat_vec(rot, v)
            q = (q[0] + loc[0], q[1] + loc[1], q[2] + loc[2])
            q = mat_vec(T, q)
            world.append((q[0] + t[0], q[1] + t[1], q[2] + t[2]))

        cnt = 0
        for f in local_tris:
            if len(f) < 3:
                continue
            for k2 in range(1, len(f) - 1):
                self.tris.append((world[f[0]], world[f[k2]], world[f[k2 + 1]]))
                self.tags.append(name or kind)
                cnt += 1
        if cnt:
            self.objects.append((name or kind, len(verts), cnt))

        child_T = mat_mul(T, rot)
        base = mat_vec(T, loc)
        child_t = (base[0] + t[0], base[1] + t[1], base[2] + t[2])
        for _ in range(kids):
            if i >= self.n:
                break
            i = self._block(i, child_T, child_t)
        return i


def load(name, offset=(0, 0, 0), rot=None, pre=(0, 0, 0), quiet=False, base_dz=0.0, obj_dz=None):
    """读取部件 -> 转到 FG 坐标 -> 加 pre -> 旋转 -> 平移 -> 施加 dz（按对象名覆盖 base_dz）

    obj_dz: {对象名前缀: dz}，用于起落架减震压缩
    """
    p = AcParser(os.path.join(AC_DIR, name)).parse()
    out = []
    for tri, tag in zip(p.tris, p.tags):
        pts = []
        for v in tri:
            fg = ac2fg(v)
            fg = (fg[0] + pre[0], fg[1] + pre[1], fg[2] + pre[2])
            if rot is not None:
                fg = mat_vec(rot, fg)
            pts.append((fg[0] + offset[0], fg[1] + offset[1], fg[2] + offset[2]))
        dz = base_dz
        if obj_dz:
            for key, val in obj_dz.items():
                if tag.startswith(key):
                    dz = val
                    break
        if dz:
            pts = [(q[0], q[1], q[2] + dz) for q in pts]
        out.append(tuple(pts))
    if not quiet and out:
        pts = [v for tri in out for v in tri]
        bb = bbox(pts)
        print(f'  {name:<28} 面={len(out):>7}  x[{bb[0][0]:7.2f},{bb[0][1]:6.2f}]'
              f'  y[{bb[1][0]:7.2f},{bb[1][1]:6.2f}]  z[{bb[2][0]:6.2f},{bb[2][1]:6.2f}]')
    return out


def bbox(pts):
    return [(min(p[k] for p in pts), max(p[k] for p in pts)) for k in range(3)]


def add(*vs):
    return tuple(sum(v[i] for v in vs) for i in range(3))


def main():
    ROOT = (-18.8499, 0.0, 1.7005004)
    WING = (15.28, 0.0, -1.06019)
    ENG = (-1.38, 5.755, -1.0170087)
    CORE_DX = 0.941
    PITCH = 2.2
    HEADING = 1.0
    COMP = 0.60   # 停放状态减震压缩行程（FG 模型为全伸长姿态，比实机高约 0.6 m）

    tris = []
    print('部件（FG 机体坐标，米）：')
    tris += load('a320.fuselage.ac', ROOT, base_dz=-COMP)
    tris += load('a320.wings.ac', add(ROOT, WING), base_dz=-COMP)
    tris += load('a320.winglets.ac', add(ROOT, WING), base_dz=-COMP)
    tris += load('a320.hstab.ac', add(ROOT, (34.1512207, 0, 0)), base_dz=-COMP)
    tris += load('a320.vstab.ac', add(ROOT, (32.2535728, 0, 0)), base_dz=-COMP)

    for side, tag in ((-1, 'left'), (1, 'right')):
        eng_off = add(ROOT, WING, (ENG[0], side * ENG[1], ENG[2]))
        rot = mat_mul(rot_z(-side * HEADING), rot_y(PITCH))
        tris += load('a320.nacelle.cfm.ac', eng_off, rot, base_dz=-COMP)
        tris += load('cfm56.ac', eng_off, rot, pre=(CORE_DX, 0, 0), base_dz=-COMP)
        tris += load(f'a320.pylon.cfm.{tag}.ac', eng_off, rot, base_dz=-COMP)

    # 起落架（FG 定义：NLG x=7.83,z=-1.8306；MLG x=20.318,y=±3.795,z=-3.9469）
    # FG 的模型是"减震全伸长"姿态，比实机停放高约 0.6 m；
    # 按压停状态压缩：机身/支柱外筒下沉 COMP，活塞+机轮+剪式连杆保持（dz 覆盖）
    LOWER = {'OLEO': 0.0, 'AXLE': 0.0, 'LINK': 0.0, 'D_STRUCT.L': 0.0, 'AC': 0.0}
    NLG = add(ROOT, (7.83, 0, -1.8306008))
    tris += load('a320.nlg.ac', NLG, base_dz=-COMP, obj_dz=LOWER)
    tris += load('a320.nlg.tires.ac', add(NLG, (-0.3061469, 0, -1.9329357)), rot_y(9))
    for side in (-1, 1):
        MLG = add(ROOT, (20.3180764, side * 3.795, -3.9469424))
        tris += load(f'a320.mlg.{"left" if side < 0 else "right"}.ac', MLG, base_dz=-COMP, obj_dz=LOWER)
        tris += load('a320.mlg.tires.ac', MLG)

    pts = [v for tri in tris for v in tri]
    bb = bbox(pts)
    # 落地：整体下移，使轮胎最低点 z=0
    dz = bb[2][0]
    tris = [(tuple((p[0], p[1], p[2] - dz) for p in tri)) for tri in tris]
    pts = [v for tri in tris for v in tri]
    bb = bbox(pts)
    dims = [b - a for a, b in bb]
    print(f'\n落地修正：整体下移 {dz:+.3f} m（轮胎接触面 z=0）')
    print(f'合计三角面: {len(tris)}')
    print(f'包围盒 x[{bb[0][0]:.2f},{bb[0][1]:.2f}] y[{bb[1][0]:.2f},{bb[1][1]:.2f}] z[{bb[2][0]:.2f},{bb[2][1]:.2f}]')
    print(f'尺寸: 长 {dims[0]:.2f} m  翼展 {dims[1]:.2f} m  高 {dims[2]:.2f} m')
    print('A320-200 实机: 长 37.57 / 翼展 34.10（带翼梢小翼 35.80）/ 停放高度 11.76')

    out = os.path.join(HERE, 'A320_airframe.stl')
    with open(out, 'wb') as fh:
        fh.write(b'A320-200 outer surface (FGMEMBERS/A320-family, GPL-2.0)'.ljust(80, b' '))
        fh.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            fh.write(struct.pack('<12fH', 0, 0, 0, *a, *b, *c, 0))
    print(f'\nSTL: {out}  ({os.path.getsize(out) / 1024 / 1024:.2f} MB)')


if __name__ == '__main__':
    main()
