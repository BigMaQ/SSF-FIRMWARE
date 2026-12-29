
from pathlib import Path
BASE = Path("src")
SW = 320
data = (BASE/"rose_336.bin").read_bytes()
px = [0]*(SW*SW); pos = k = 0
while k+2 < len(data) and pos < SW*SW:
    n = data[k]; v = (data[k+1]<<8)|data[k+2]
    e = min(pos+n, SW*SW)
    for i in range(pos, e): px[i] = v
    pos = e; k += 3
print(f"dekodiert {pos}/{SW*SW}, verschiedene Farben: {len(set(px))}")
# Kanal-Mittelwerte der nicht-schwarzen Pixel
r=g=b=n=0
for v in px:
    R=(v>>11)&0x1F; G=(v>>5)&0x3F; B=v&0x1F
    if R+G+B > 6:
        r+=R; g+=G; b+=B; n+=1
if n:
    print(f"helle Pixel: {n}")
    print(f"  Mittel R {r/n:.1f}/31  G {g/n:.1f}/63  B {b/n:.1f}/31")
    print(f"  -> {'BLAU-STICH!' if b > (r/31)*31*1.3 else 'neutral'}")

# xterm-nah: haeufigste Farben
from collections import Counter
c = Counter(px)
print("Top 6 Farben (RGB565 -> R/G/B):")
for v, cnt in c.most_common(6):
    print(f"  0x{v:04X}: {cnt:6d}  R{(v>>11)&0x1F:2d} G{(v>>5)&0x3F:2d} B{v&0x1F:2d}")
