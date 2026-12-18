#!/usr/bin/env python3
import struct, math

p = ('/home/ubuntu/airobot_ws/install/crane_plus_description/share/crane_plus_description/'
     'meshes/collision/Hand_collision_20201013.stl')
d = open(p, 'rb').read()
n = struct.unpack('<I', d[80:84])[0]
th = -1.570795
c, s = math.cos(th), math.sin(th)
pts = []
for i in range(n):
    off = 84 + i * 50 + 12
    x, y, z = struct.unpack('<3f', d[off:off + 12])
    xr = x * c + z * s
    zr = -x * s + z * c
    pts.append((xr, y, zr))

print('n verts', len(pts))
xs = sorted(p[0] for p in pts); ys = sorted(p[1] for p in pts); zs = sorted(p[2] for p in pts)
print('x', round(xs[0],4), round(xs[-1],4))
print('y', round(ys[0],4), round(ys[-1],4))
print('z', round(zs[0],4), round(zs[-1],4))

# z方向スライスごとの範囲
for z0 in [0.0, 0.02, 0.04, 0.05, 0.06, 0.07, 0.08, 0.085]:
    sel = [p for p in pts if p[2] >= z0]
    if not sel: continue
    print(f'z>={z0:.3f}: n={len(sel)}  x[{min(p[0] for p in sel):+.4f},{max(p[0] for p in sel):+.4f}]  y[{min(p[1] for p in sel):+.4f},{max(p[1] for p in sel):+.4f}]')
