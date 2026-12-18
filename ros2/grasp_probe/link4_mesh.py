#!/usr/bin/env python3
import struct, math, glob, os

base = ('/home/ubuntu/airobot_ws/install/crane_plus_description/share/crane_plus_description/'
        'meshes/collision/')
print(os.listdir(base))
for fn in os.listdir(base):
    if 'Link4' in fn or 'Hand' in fn or 'Link3' in fn:
        p = base + fn
        d = open(p, 'rb').read()
        n = struct.unpack('<I', d[80:84])[0]
        pts = []
        for i in range(n):
            off = 84 + i * 50 + 12
            pts.append(struct.unpack('<3f', d[off:off + 12]))
        for ax in range(3):
            v = [q[ax] for q in pts]
            print(f'{fn}: ax{ax} [{min(v):+.4f},{max(v):+.4f}]', end='  ')
        print(' n=', n)
