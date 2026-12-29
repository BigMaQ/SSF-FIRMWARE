
from pathlib import Path
import math
BASE = Path("src")
W = 294
data = (BASE/"rose_336.bin").read_bytes()
px = [0]*(W*W); pos = k = 0
while k+2 < len(data) and pos < W*W:
    n = data[k]; v = (data[k+1]<<8)|data[k+2]
    e = min(pos+n, W*W)
    for i in range(pos, e): px[i] = v
    pos = e; k += 3

def grey(w):
    return ((w>>11 & 0x1F)*8 + (w>>5 & 0x3F)*4 + (w & 0x1F)*8)/3

cx = cy = 146.5
print("Radialprofil: Anteil heller Pixel je Ring (fein)")
for r in range(60, 130, 3):
    tot = hell = 0
    for a in range(0, 360, 2):
        x = int(round(cx + r*math.cos(math.radians(a))))
        y = int(round(cy + r*math.sin(math.radians(a))))
        if 0 <= x < W and 0 <= y < W:
            tot += 1
            if grey(px[y*W+x]) > 40: hell += 1
    balken = "#" * int(hell/tot*60)
    print(f"  R{r:3d}: {hell/tot*100:5.1f} %  {balken}")
