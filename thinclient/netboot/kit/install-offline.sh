#!/bin/sh
# ---------------------------------------------------------------------------
# Erster Teil der Einrichtung — läuft WÄHREND der Installation im Zielsystem
# (preseed late_command, "in-target", also ohne Netz und ohne Fragen).
#
# Hier landet alles, was ohne Internet geht:
#   * Konfigdateien (/etc/fdc) inklusive Token
#   * X-Sitzung auf tty1 mit Autologin von ssf
#   * sudo-Rechte für den Agent (nur die drei erlaubten Kommandos)
#   * die Unit für den zweiten Teil (fdc-firstboot)
#
# Der zweite Teil (Pakete, Repo, Updates) läuft beim ersten Start mit Netz:
# /opt/fdc/firstboot.sh — gestartet von fdc-firstboot.service.
# ---------------------------------------------------------------------------
set -eu

QUELLE=/root/fdc-iso
echo "== FDC Installer: Offline-Teil =="

mkdir -p /etc/fdc /var/lib/fdc /opt/fdc

# --- Token: pro ISO erzeugt, steht neben dem ISO-Abbild in der Zugangsdatei ---
if [ ! -s /etc/fdc/agent.token ]; then
    printf '%s\n' "@TOKEN@" > /etc/fdc/agent.token
fi
chmod 640 /etc/fdc/agent.token
chown root:ssf /etc/fdc/agent.token 2>/dev/null || true

# --- Konfiguration: leeres Panel-Layout ⇒ der Client zeigt den Einrichtungs- --
#     Hinweis, bis das FDC ihm Panels zuweist.
cat > /etc/fdc/panels.json <<'JSON'
{
  "engine": "",
  "panels": []
}
JSON
cat > /etc/fdc/power.json <<'JSON'
{
  "an": true,
  "leerlauf_min": 30,
  "auto_off_min": 60
}
JSON
cat > /etc/fdc/auto.json <<'JSON'
{
  "firmware_auto": true,
  "os_auto": false,
  "auto_reboot": false,
  "os_auto_abstand_h": 24.0,
  "os_auto_zeit": 0.0
}
JSON
cat > /etc/fdc/ota.json <<'JSON'
{
  "manifest": "https://gitlab.pcq-online.com/BigMaQ/SSF-FIRMWARE/-/raw/main/thinclient/version.json",
  "abstand_h": 6.0
}
JSON
chmod 644 /etc/fdc/*.json
# Der Agent und der Viewer laufen als ssf — sonst scheitert jedes Speichern
# eines Layouts mit „Permission denied" (der Installer schreibt als root).
chown -R ssf:ssf /etc/fdc 2>/dev/null || true
chmod 755 /etc/fdc
# Token bleibt root:ssf 640 — der Dienst braucht nur Lesen, das Geheimnis
# gehört nicht dem Dienst-Benutzer.
chown root:ssf /etc/fdc/agent.token 2>/dev/null || true
chmod 640 /etc/fdc/agent.token

# --- Zeit: NTP einrichten (leere CMOS-Batterie ⇒ Box startet in der Vergangenheit)
# Ohne richtige Uhr scheitert jedes TLS — kein OTA, kein apt. Die Vorlage steht
# auf dem Medium; systemd-timesyncd holt die Zeit beim ersten Netz.
if [ -s "$QUELLE/timesyncd.conf" ]; then
    install -m 644 "$QUELLE/timesyncd.conf" /etc/systemd/timesyncd.conf
fi
# Lokaler Zeitserver aus dem Build (nur wenn der Build ihn mitgab — fremde
# Netze haben keinen DC, dort bleibt es bei den öffentlichen Pools)
if [ -s "$QUELLE/timesyncd-lokal.conf" ]; then
    mkdir -p /etc/systemd/timesyncd.conf.d
    install -m 644 "$QUELLE/timesyncd-lokal.conf" /etc/systemd/timesyncd.conf.d/90-lokal.conf
fi
systemctl enable systemd-timesyncd 2>/dev/null || true
timedatectl set-ntp true 2>/dev/null || true

# --- Seriennummer: steht ab dem ersten Start fest ---------------------------
# Ohne das meldet sich der Agent zuerst mit der MAC-Kennung und nach dem
# ersten Start mit dem echten Service-Tag — das FDC sieht zwei Geräte.
install -m 755 "$QUELLE/serial-erzeugen.sh" /opt/fdc/serial-erzeugen.sh
# Uhrzeit-Werkzeug: ohne richtige Uhr scheitert JEDES TLS-Update
install -m 755 "$QUELLE/clock-fix.sh" /opt/fdc/clock-fix.sh
install -d /opt/fdc/tools
install -m 644 "$QUELLE/clock_sync.py" /opt/fdc/tools/clock_sync.py
# Build-Datum für die Uhr-Plausibilitätsprüfung des Viewers
[ -s "$QUELLE/BUILDDATE" ] && install -m 644 "$QUELLE/BUILDDATE" /opt/fdc/BUILDDATE
/opt/fdc/serial-erzeugen.sh /etc/fdc/serial || echo "WARNUNG: Seriennummer nicht lesbar"
cat /etc/fdc/serial 2>/dev/null | sed 's/^/   Seriennummer: /'

# --- Erste Sprachwahl vom Installer (bereits geschrieben) --------------------
[ -s /etc/fdc/lang ] || echo en > /etc/fdc/lang
chmod 644 /etc/fdc/lang

# --- X-Sitzung: tty1 mit Autologin von ssf, startx aus .bash_profile ---------
install -d -o ssf -g ssf /home/ssf
cp "$QUELLE/xinitrc" /home/ssf/.xinitrc
cp "$QUELLE/bash_profile-add" /home/ssf/.bash_profile
chown ssf:ssf /home/ssf/.xinitrc /home/ssf/.bash_profile
chmod 755 /home/ssf/.xinitrc

mkdir -p /etc/systemd/system/getty@tty1.service.d
cat > /etc/systemd/system/getty@tty1.service.d/autologin.conf <<'CONF'
# FDC-Client: Konsole auf tty1 automatisch als ssf — dort startet X, und der
# Viewer läuft als Dienst darauf (fdc-panel.service wartet auf X :0).
[Service]
ExecStart=
ExecStart=-/sbin/agetty --autologin ssf --noclear %I $TERM
Type=idle
CONF
systemctl enable getty@tty1.service 2>/dev/null || true
# WLAN-Wächter ab dem ersten Start aktiv: er entscheidet selbst zwischen
# LAN / WLAN / Einrichtungs-AP — ohne ihn bleibt die Box nach dem Ziehen des
# Kabels stumm (kein AP, keine Seite, nichts am Bildschirm zu tun).
systemctl enable fdc-wlan-setup.service 2>/dev/null || true

# --- sudo: der Agent darf genau fünf Kommandos (kein Freibrief) --------------
cat > /etc/sudoers.d/fdc-panel <<'CONF'
ssf ALL=(root) NOPASSWD: /usr/bin/systemctl restart fdc-panel
ssf ALL=(root) NOPASSWD: /usr/bin/systemctl is-active fdc-panel
ssf ALL=(root) NOPASSWD: /usr/bin/systemctl reboot
ssf ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff
ssf ALL=(root) NOPASSWD: /usr/bin/systemd-run --unit=fdc-ota-install --collect --description=FDC OTA-Installation /usr/bin/python3 /opt/fdc/tools/ota_update.py --installieren
ssf ALL=(root) NOPASSWD: /usr/bin/systemd-run --unit=fdc-os-install --collect --description=FDC OS-Update /usr/bin/python3 /opt/fdc/tools/os_update.py --installieren
CONF
chmod 440 /etc/sudoers.d/fdc-panel

# --- Einrichtungs-Dienst für den ersten Start (holt Netz, Pakete, Repo) ------
cp "$QUELLE/fdc-firstboot.service" /etc/systemd/system/fdc-firstboot.service
cp "$QUELLE/firstboot.sh" /opt/fdc/firstboot.sh
chmod 755 /opt/fdc/firstboot.sh

# --- Hostname eindeutig: fdc-<letzte 6 der MAC> ------------------------------
MAC=$(cat /sys/class/net/*/address 2>/dev/null | grep -Ev '^00:00:00:00:00:00$' \
      | head -1 | tr -d ':' | tr 'A-F' 'a-f')
if [ -n "${MAC:-}" ]; then
    echo "fdc-$(printf '%s' "$MAC" | cut -c7-12)" > /etc/hostname
    sed -i "s/^\s*127\.0\.1\.1.*/127.0.1.1\t$(cat /etc/hostname)/" /etc/hosts 2>/dev/null || true
fi

echo "== Offline-Teil fertig — beim ersten Start folgt der Rest (Netz nötig) =="
