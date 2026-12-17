"""从 .ac 部件直接构建 ESDF（有符号距离场），保留 part_id

输出自定义二进制 a320_esdf.bin，便于 C++ 侧无依赖读取：
  magic  'ESDF' (4B) | version int32 | nx,ny,nz int32 | pitch float32 | origin(3) float32
  sdf  float32[nx*ny*nz]   (+ 在外, - 在内, 单位米)
  pid  uint8  [nx*ny*nz]   (0=自由/内部填充, >0=部件编号)
索引顺序 k*nx*ny + j*nx + i  (x 最快变)
"""
import os, struct, time, numpy as np, trimesh
from scipy import ndimage

import assemble as A

HERE = os.path.dirname(os.path.abspath(__file__))
PITCH = 0.10
COMP, LOWER = 0.60, {'OLEO': 0.0, 'AXLE': 0.0, 'LINK': 0.0, 'D_STRUCT.L': 0.0, 'AC': 0.0}

ROOT = (-18.8499, 0.0, 1.7005004)
WING = (15.28, 0.0, -1.06019)
ENG = (-1.38, 5.755, -1.0170087)
CORE_DX, EN_PITCH, EN_HEAD = 0.941, 2.2, 1.0


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def build_parts():
    """与 assemble.py 完全相同的装配关系，但保留每个部件的三角形"""
    parts = []          # [(pid, name, tris ndarray (m,3,3))]

    def put(pid, name, tris):
        if tris:
            parts.append((pid, name, np.array(tris, dtype=np.float64)))

    put(1, 'fuselage', A.load('a320.fuselage.ac', ROOT, quiet=True, base_dz=-COMP))
    put(2, 'wings', A.load('a320.wings.ac', add(ROOT, WING), quiet=True, base_dz=-COMP))
    put(3, 'winglets', A.load('a320.winglets.ac', add(ROOT, WING), quiet=True, base_dz=-COMP))
    put(4, 'hstab', A.load('a320.hstab.ac', add(ROOT, (34.1512207, 0, 0)), quiet=True, base_dz=-COMP))
    put(5, 'vstab', A.load('a320.vstab.ac', add(ROOT, (32.2535728, 0, 0)), quiet=True, base_dz=-COMP))
    for side, tag, pid0 in ((-1, 'left', 6), (1, 'right', 8)):
        eng_off = add(add(ROOT, WING), (ENG[0], side * ENG[1], ENG[2]))
        rot = A.mat_mul(A.rot_z(-side * EN_HEAD), A.rot_y(EN_PITCH))
        put(pid0, f'nacelle.{tag}', A.load('a320.nacelle.cfm.ac', eng_off, rot, quiet=True, base_dz=-COMP))
        put(pid0 + 1, f'core.{tag}', A.load('cfm56.ac', eng_off, rot, pre=(CORE_DX, 0, 0), quiet=True, base_dz=-COMP))
        put(10 + (side + 1) // 2, f'pylon.{tag}',
            A.load(f'a320.pylon.cfm.{tag}.ac', eng_off, rot, quiet=True, base_dz=-COMP))
    NLG = add(ROOT, (7.83, 0, -1.8306008))
    put(12, 'nlg', A.load('a320.nlg.ac', NLG, base_dz=-COMP, obj_dz=LOWER, quiet=True))
    put(13, 'nlg.tires', A.load('a320.nlg.tires.ac', add(NLG, (-0.3061469, 0, -1.9329357)),
                                A.rot_y(9), quiet=True))
    put(14, 'mlg.left', A.load('a320.mlg.left.ac', add(ROOT, (20.3180764, -3.795, -3.9469424)),
                               base_dz=-COMP, obj_dz=LOWER, quiet=True))
    put(15, 'mlg.right', A.load('a320.mlg.right.ac', add(ROOT, (20.3180764, 3.795, -3.9469424)),
                                base_dz=-COMP, obj_dz=LOWER, quiet=True))
    for side, pid in ((-1, 16), (1, 17)):
        put(pid, f'tires.{side}', A.load('a320.mlg.tires.ac',
                                        add(ROOT, (20.3180764, side * 3.795, -3.9469424)), quiet=True))
    return parts


def main():
    t0 = time.time()
    parts = build_parts()
    # 与交付的 STL 对齐：轮胎最低点落到 z=0
    dz = min(t.reshape(-1, 3)[:, 2].min() for _, _, t in parts)
    parts = [(pid, name, t - np.array([0.0, 0.0, dz])) for pid, name, t in parts]
    print(f'落地归零 dz={dz:+.3f} m')
    allpts = np.concatenate([t.reshape(-1, 3) for _, _, t in parts])
    lo = allpts.min(0) - 3 * PITCH
    hi = allpts.max(0) + 3 * PITCH
    nx, ny, nz = (np.ceil((hi - lo) / PITCH).astype(int))
    print(f'部件 {len(parts)} 个 | 网格 {nx}x{ny}x{nz} = {nx*ny*nz/1e6:.1f} M 体素 | bbox {hi-lo}')

    surf = np.zeros((nz, ny, nx), dtype=bool)
    pid = np.zeros((nz, ny, nx), dtype=np.uint8)

    for part_id, name, tris in parts:
        m = trimesh.Trimesh(vertices=tris.reshape(-1, 3), faces=np.arange(len(tris) * 3).reshape(-1, 3),
                            process=False)
        vg = m.voxelized(pitch=PITCH).fill()          # 先取该部件的表体素
        pts = vg.points                                # 体素中心（世界坐标）
        idx = np.floor((pts - lo) / PITCH).astype(int)
        ok = np.all((idx >= 0) & (idx < np.array([nx, ny, nz])), axis=1)
        idx = idx[ok]
        surf[idx[:, 2], idx[:, 1], idx[:, 0]] = True
        sel = pid[idx[:, 2], idx[:, 1], idx[:, 0]] == 0
        pid[idx[sel, 2], idx[sel, 1], idx[sel, 0]] = part_id
        print(f'  {name:<16} pid={part_id:<3} 表面体素 {len(idx):>7}  ({time.time()-t0:.0f}s)')

    # 封缝 → 填内部 → 还原尺寸：得到"实体"占据
    sealed = ndimage.binary_dilation(surf, iterations=1)
    filled = ndimage.binary_fill_holes(sealed)
    solid = ndimage.binary_erosion(filled, iterations=1)
    print(f'实体体素 {solid.sum()/1e6:.2f} M（含机舱等内腔，作为障碍） {time.time()-t0:.0f}s')

    # 有符号距离：外为正、内为负
    d_out = ndimage.distance_transform_edt(~solid)
    d_in = ndimage.distance_transform_edt(solid)
    sdf = np.where(solid, -d_in, d_out).astype(np.float32) * np.float32(PITCH)
    # 半体素偏置修正：两个 EDT 各自从体素中心量到最近的异类体素中心，
    # 真实表面位于两中心之间，故内外两侧的距离都偏大半个体素。
    # 不减掉它，0.75 m 的安全距离实际只有 0.70 m，且首层梯度会被抬到 1.5。
    sdf = np.sign(sdf) * np.maximum(np.abs(sdf) - np.float32(0.5 * PITCH), 0.0).astype(np.float32)
    print(f'ESDF 范围 [{sdf.min():.2f}, {sdf.max():.2f}] m（已减半体素偏置）  {time.time()-t0:.0f}s')

    # 地面以上截断：z<0 视为自由（飞机停在 z=0）
    out = os.path.join(HERE, 'a320_esdf.bin')
    with open(out, 'wb') as f:
        f.write(b'ESDF')
        f.write(struct.pack('<i', 1))
        f.write(struct.pack('<3i', nx, ny, nz))
        f.write(struct.pack('<f', PITCH))
        f.write(struct.pack('<3f', *lo.astype(np.float32)))
        f.write(sdf.tobytes(order='C'))
        f.write(pid.tobytes(order='C'))
    print(f'写出 {out}  ({os.path.getsize(out)/1024/1024:.1f} MB)  总耗时 {time.time()-t0:.0f}s')

    np.savez_compressed(os.path.join(HERE, 'a320_esdf.npz'), sdf=sdf, pid=pid, pitch=PITCH, origin=lo)
    print('同时保存 npz 便于 Python 侧复查')


if __name__ == '__main__':
    main()
