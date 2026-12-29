from pathlib import Path

SRC = Path("/mnt/interchange/Project A320/Python/firmware/source/ddrmi")

# ---------------------------------------------------------------------------
# 1) Farbtest in drawBild(): drei Stufen der Kette sichtbar machen
# ---------------------------------------------------------------------------
p = SRC / "src/CC_DDRMI.cpp"
t = p.read_text(encoding="utf-8")

marker = "    lcd.fillScreen(0);\n\n    // Rose: dreht gegen den Heading"
assert marker in t, "drawBild-Marker nicht gefunden"

test_block = r"""    lcd.fillScreen(0);

#if DDRMI_FARBTEST
    // ---- FARBTEST ---------------------------------------------------------
    // Jede Reihe zeigt eine andere Stufe der Zeichenkette. Aus dem Foto laesst
    // sich ablesen, an welcher Stelle die Farben kippen.
    //  1) fillRect direkt auf den 8-Bit-Canvas
    //  2) 16-Bit-Sprite -> pushSprite auf den Canvas
    //  3) 16-Bit-Sprite -> pushRotateZoom auf den Canvas (wie die Rose)
    //  4) direkt auf das Panel (in displaycfgComposite)
    {
        static const uint16_t farbe[8] = {
            0x0000, 0xF800, 0x07E0, 0x001F, 0x07FF, 0xF81F, 0xFFE0, 0xFFFF };
        for (int i = 0; i < 8; ++i)
            lcd.fillRect(i * 60, 20, 60, 70, farbe[i]);

        static LGFX_Sprite test(&lcd);
        if (!test.getBuffer()) {
            test.setPsram(true); test.setColorDepth(16);
            test.createSprite(480, 70);
        }
        if (test.getBuffer()) {
            for (int i = 0; i < 8; ++i) test.fillRect(i * 60, 0, 60, 70, farbe[i]);
            test.pushSprite(&lcd, 0, 110);
            test.pushRotateZoom(&lcd, 240, 280, 0.0f, 1.0f, 1.0f);
        }
    }
#endif

    // Rose: dreht gegen den Heading"""

t = t.replace(marker, test_block, 1)
t = t.replace("void CC_DDRMI::drawBild()",
              "#define DDRMI_FARBTEST 1\n\nvoid CC_DDRMI::drawBild()", 1)

alt_rose = "    if (rose.getBuffer()) {\n        // Ohne Colorkey"
assert alt_rose in t
t = t.replace(alt_rose, "    if (!DDRMI_FARBTEST && rose.getBuffer()) {\n        // Ohne Colorkey", 1)

alt_ovl = "    if (ovl.getBuffer()) {\n        ovl.pushSprite(&lcd, 0, 0, DDRMI_COLORKEY);"
assert alt_ovl in t
t = t.replace(alt_ovl,
              "    if (!DDRMI_FARBTEST && ovl.getBuffer()) {\n"
              "        ovl.pushSprite(&lcd, 0, 0, DDRMI_COLORKEY);", 1)

p.write_text(t, encoding="utf-8")
print("OK  drawBild: Farbtest-Reihen 1-3 eingebaut, Rose/Overlay uebersprungen")

# ---------------------------------------------------------------------------
# 2) Reihe 4 in displaycfgComposite(): direkt auf das Panel
# ---------------------------------------------------------------------------
q = SRC / "src/displaycfg.cpp"
s = q.read_text(encoding="utf-8")

alt = ("    if (displaycfgIdentity(cfg)) {\n"
       "        lcd.pushSprite(&lcdPanel, 0, 0);\n"
       "        return;\n"
       "    }")
assert alt in s, "composite-Marker nicht gefunden"

neu = r"""    if (displaycfgIdentity(cfg)) {
        lcd.pushSprite(&lcdPanel, 0, 0);
#if DDRMI_FARBTEST
        {   // Reihe 4: direkt auf das Panel, ohne Canvas und ohne Palette
            static const uint16_t f[8] = { 0x0000, 0xF800, 0x07E0, 0x001F,
                                           0x07FF, 0xF81F, 0xFFE0, 0xFFFF };
            for (int i = 0; i < 8; ++i)
                lcdPanel.fillRect(i * 60, 390, 60, 70, f[i]);
        }
#endif
        return;
    }"""

s = s.replace(alt, neu, 1)
q.write_text(s, encoding="utf-8")
print("OK  displaycfgComposite: Reihe 4 (direkt aufs Panel) eingebaut")
