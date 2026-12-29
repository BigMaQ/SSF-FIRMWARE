
from pathlib import Path
p = Path("src/CC_DDRMI.cpp"); t = p.read_text(encoding="utf-8")
alt = "#define ROSE_KANTE      294          // Rosen-Sprite (R147 im 480er-Bild)"
neu = ("// 320 statt 294: der Skalenring hat R147 und braucht Luft zum Rand, sonst\n"
       "// schneidet der Sprite ihn an und ROSE_KANTE/Inhalt passen nicht mehr.\n"
       "#define ROSE_KANTE      320          // Rosen-Sprite, Skalenring R147 mittig")
assert alt in t, "ROSE_KANTE-Define nicht gefunden"
t = t.replace(alt, neu, 1)
p.write_text(t, encoding="utf-8")
print("OK  ROSE_KANTE 294 -> 320")
