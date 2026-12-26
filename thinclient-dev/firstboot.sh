#!/bin/sh
# ---------------------------------------------------------------------------
# Zweiter Teil der Einrichtung — läuft beim ERSTEN Start als root, mit Netz.
#
# Reihenfolge (so mit Markus abgestimmt):
#   1. Netz abwarten; ohne Kabel den WLAN-Einrichtungsmodus starten
#   2. Abhängigkeiten installieren (X, Qt, Netz, Werkzeuge)
#   3. Basisinstallation aus GitLab ziehen (Fallback GitHub)
#   4. Dienste einrichten und starten
#   5. System-Updates einspielen
#   6. Neustart falls nötig — danach läuft der Client im Beacon-Modus und zeigt
#      „Bitte Panel im FDC einrichten", bis das FDC ihn zuordnet.
#
# Ergebnis und Verlauf: /var/lib/fdc/firstboot.log
# ---------------------------------------------------------------------------
set -u

LOG=/var/lib/fdc/firstboot.log
MARKER=/var/lib/fdc/.firstboot-done
mkdir -p /var/lib/fdc
exec >>"$LOG" 2>&1

schritt() { echo; echo "=== $(date '+%F %T') $* ==="; }

if [ -e "$MARKER" ]; then
    echo "erster Start war schon — nichts zu tun"
    exit 0
fi

echo "=== $(date '+%F %T') FDC-Client: erster Start ==="

# Lebenszeichen an den FCC: der Installer hat 90 % gemeldet („Offline-Teil
# fertig"), jetzt laeuft der erste Start (apt, git, xorg — das dauert Minuten).
# Ohne diese Zeile steht im FCC nur „90 %" und es sieht aus, als haenge es.
if [ -s /etc/fdc/fcc-url ]; then
    curl -fsS --max-time 5 "$(cat /etc/fdc/fcc-url)/progress?step=log&text=firstboot+laeuft" \
        >/dev/null 2>&1 || true
fi
export DEBIAN_FRONTEND=noninteractive
APT="apt-get -y -qq -o Dpkg::Options::=--force-confold -o Dpkg::Options::=--force-confdef"

# --- 0. Laufende Einrichtung sichtbar machen --------------------------------
# Solange diese Datei liegt, verweigert der Agent Herunterfahren/Neustart
# (tools/panel_agent.py). Ein Reboot mitten in apt hinterlaesst ein halb
# konfiguriertes dpkg — dann fehlt der X-Server und der Viewer startet nie.
LAEUFT=/var/lib/fdc/.firstboot-laeuft
echo "$$" > "$LAEUFT"
trap 'rm -f "$LAEUFT"' EXIT INT TERM

# --- 0b. Halb fertige Paketdatenbank reparieren ----------------------------
# Kam ein Reboot oder Stromausfall mitten in apt, sind Pakete entpackt aber
# nicht konfiguriert. Jedes weitere apt laeuft dann auf Fehler; Pakete wie
# xserver-xorg fehlen still. Deshalb erst aufraeumen, dann installieren.
if dpkg --audit 2>/dev/null | grep -q . || dpkg -l 2>/dev/null | grep -qE '^i[UF] '; then
    echo "dpkg halb fertig — ziehe es gerade"
    dpkg --configure -a || true
    $APT -f install || true
fi

# --- 1. Netz ---------------------------------------------------------------
netz_da() {
    # Ein Ziel im Internet erreichen ist der ehrlichste Test (DNS + Routing).
    for _ in 1 2 3; do
        ping -c1 -W2 1.1.1.1 >/dev/null 2>&1 && return 0
        sleep 2
    done
    return 1
}

schritt "Netz prüfen"
if ! netz_da; then
    echo "kein Netz über Kabel — WLAN-Einrichtung starten (Anleitung am Bildschirm)"
    systemctl start fdc-wlan-setup.service 2>/dev/null || true
    # Der Einrichtungs-AP läuft, bis jemand am Handy ein WLAN einträgt.
    i=0
    while [ $i -lt 900 ]; do          # 30 Minuten Gnadenfrist
        netz_da && break
        i=$((i + 5))
        sleep 5
    done
    systemctl stop fdc-wlan-setup.service 2>/dev/null || true
    if ! netz_da; then
        echo "FEHLER: kein Netz nach 30 min — absichtlich KEIN Marker gesetzt,"
        echo "        der Dienst versucht es beim nächsten Start erneut."
        exit 1
    fi
fi
echo "Netz steht"

# --- 1b. Uhrzeit -----------------------------------------------------------
# Vor jedem TLS-Zugriff: eine falsche Uhr lässt jedes Zertifikat „not yet
# valid" aussehen und apt seit Debian 12 ebenfalls scheitern. Das Werkzeug ist
# schon bei der Installation mitgekommen (install-offline.sh).
schritt "Uhrzeit prüfen"
# Umlaute im Kommentar wären hier egal, die Zeilen darunter nicht: erst NTP
# scharf schalten (installiert die Vorlage vom Medium), dann als Notnagel die
# Zeit aus dem Date-Kopf einer HTTP-Antwort holen — das braucht kein TLS.
if [ -s /root/fdc-iso/timesyncd.conf ]; then
    install -m 644 /root/fdc-iso/timesyncd.conf /etc/systemd/timesyncd.conf
fi
if [ -s /root/fdc-iso/timesyncd-lokal.conf ]; then
    mkdir -p /etc/systemd/timesyncd.conf.d
    install -m 644 /root/fdc-iso/timesyncd-lokal.conf /etc/systemd/timesyncd.conf.d/90-lokal.conf
fi
systemctl enable --now systemd-timesyncd 2>/dev/null || true
timedatectl set-ntp true 2>/dev/null || true
[ -x /opt/fdc/clock-fix.sh ] && /opt/fdc/clock-fix.sh || true

# --- 2. Abhängigkeiten -----------------------------------------------------
schritt "Paketlisten und Abhängigkeiten"
# --- 2a. Offline-Pool ZUERST -------------------------------------------------
# Das Kit bringt die Pakete mit, ohne die der Client nach dem Neustart gar nicht
# erst startet: X-Server, X-Sitzung, Qt/PySide6, Bildstrom-Modul, Netz.
# Beim Netzboot kommt ALLES andere aus dem Internet — und genau das kam beim
# ersten Kunden nicht durch, Folge: kein xserver-xorg, startx fehlt, der Client
# haengt in der Autologin-Schleife (Feldbefund 23.12.). Deshalb Reihenfolge:
# erst der Pool (geht ohne Netz), dann das Netz (darf scheitern, blockiert nichts).
POOL_TAR=/root/fdc-iso/debs.tar.gz
POOL_DIR=/var/lib/fdc/debs
# xserver-xorg-legacy (Xorg.wrap + Xwrapper.config -> startx als normaler
# Benutzer) und libgl1-mesa-dri (glamor/modesetting) sind bei xserver-xorg nur
# Recommends — ohne sie startet die Sitzung nicht. Deshalb stehen sie hier.
PAKETE_PFLICHT="xserver-xorg xserver-xorg-legacy libgl1-mesa-dri \
        xinit x11-xserver-utils xserver-xorg-video-fbdev unclutter-xfixes \
        python3-websocket fonts-dejavu-core jq curl ca-certificates sudo systemd-timesyncd \
        openssh-server iproute2 \
        python3 python3-pyside6.qtcore python3-pyside6.qtgui python3-pyside6.qtwidgets \
        python3-pyside6.qtnetwork network-manager wpasupplicant dnsmasq-base"
PAKETE="$PAKETE_PFLICHT gnupg git"
if [ -s "$POOL_TAR" ]; then
    rm -rf "$POOL_DIR"; mkdir -p "$POOL_DIR"
    tar xzf "$POOL_TAR" -C "$POOL_DIR" 2>/dev/null || true
    if [ -s "$POOL_DIR/Packages" ]; then
        echo "  Offline-Pool: $(ls "$POOL_DIR"/*.deb 2>/dev/null | wc -l) Pakete in $POOL_DIR"
        echo "deb [trusted=yes] file:$POOL_DIR ./" > /etc/apt/sources.list.d/fdc-pool.list
        $APT update >/dev/null 2>&1 || echo "  WARNUNG: apt update mit Fehlern"
        # OHNE --no-install-recommends: xserver-xorg-legacy (setuid-Wrapper
        # fuer startx als normaler Benutzer) und libgl1-mesa-dri sind nur
        # Recommends — mit dem Schalter fehlten genau die. Der Pool ist
        # inklusive Recommends gebaut, also gibt es hier nichts zu holen.
        $APT install $PAKETE_PFLICHT \
            || echo "WARNUNG: Offline-Pool unvollstaendig (siehe oben)"
    else
        echo "  WARNUNG: $POOL_TAR enthaelt keinen Paketindex (Packages)"
    fi
else
    echo "  WARNUNG: kein Offline-Pool im Kit — alles haengt am Netz"
fi
$APT update || echo "WARNUNG: apt update mit Fehlern"
$APT install $PAKETE || echo "WARNUNG: einzelne Pakete fehlen (siehe oben)"
# Zweiter Anlauf für den Fall, dass der Installer sein Netz nicht gefunden hat
# (dann kam pkgsel nicht durch und SSH/Sudo fehlen). Kostet nichts, rettet aber
# den Zugang: ohne sshd kommt niemand mehr auf die Kiste.  python3-websocket
# gehört dazu — ohne das Modul verbindet der Viewer keinen Stream und bleibt
# schwarz, obwohl Konfiguration und Engine stimmen.
for paket in openssh-server sudo systemd-timesyncd python3-websocket; do
    dpkg-query -W -f='${Status}' "$paket" 2>/dev/null | grep -q 'install ok installed' \
        || { echo "  $paket fehlt — hole nach"; $APT install "$paket" || true; }
done
systemctl enable --now ssh 2>/dev/null || true
python3 -c 'import websocket' 2>/dev/null || echo "WARNUNG: websocket-Modul fehlt — Stream bleibt schwarz"
python3 -c 'import PySide6, PySide6.QtWidgets; print("PySide6", PySide6.__version__)' \
    || echo "WARNUNG: PySide6 nicht importierbar"

# --- X muss WIRKLICH installiert sein --------------------------------------
# Ohne xserver-xorg/xinit startet die Sitzung auf tty1 nicht: .bash_profile
# versucht startx, das fehlt, getty startet neu, Autologin, wieder startx —
# am Schirm sieht das aus wie "Anmeldung, schwarzer Schirm, Anmeldung".
# (Befund 20.65 = Pakete fehlten nach abgebrochenem apt; Feldbefund 23.12. =
# erster Kunde, woo der Netzboot-Paketlauf nicht durchkam.) Also: pruefen,
# einmal nachlegen, und wenn es fehlt ehrlich an den FCC melden.
if ! command -v startx >/dev/null 2>&1 || ! dpkg -s xserver-xorg-core >/dev/null 2>&1; then
    echo "  X fehlt nach dem Paketlauf — zweiter Anlauf"
    $APT update >/dev/null 2>&1 || true
    $APT install xserver-xorg xinit x11-xserver-utils xserver-xorg-video-fbdev \
        unclutter-xfixes || $APT -f install || true
fi
if ! command -v startx >/dev/null 2>&1; then
    echo "  WARNUNG: X fehlt weiterhin — die Sitzung auf tty1 startet nicht"
    echo "$(date -Is) X fehlt (startx nicht installiert)" >> /var/lib/fdc/firstboot.log 2>/dev/null || true
    if [ -s /etc/fdc/fcc-url ]; then
        curl -fsS --max-time 8 \
            "$(cat /etc/fdc/fcc-url)/progress?step=x_fehlt&text=X%20fehlt%20—%20apt%20hat%20nicht%20geliefert" \
            >/dev/null 2>&1 || true
    fi
else
    echo "  X ist da: $(command -v startx)"
    # Der Pool hat seinen Zweck erfuellt: runter von der eMMC (7,3 GB gesamt).
    rm -rf "$POOL_DIR" /etc/apt/sources.list.d/fdc-pool.list
fi

# --- 2b. WLAN-Firmware: Dongles brauchen non-free-firmware -------------------
# Die Installation laeuft ueber LAN (die Firmware der Realtek-NIC steckt im
# Netzboot-Initrd). Fuer den Betrieb per WLAN brauchen die USB-Dongles ihre
# Firmware — die liegt in non-free-firmware und wurde bisher NIRGENDS
# installiert (im Preseed steht apt-setup/non-free auf false). Ohne sie gibt es
# kein wlan0, und im Log steht "direct firmware load ... failed".
schritt "WLAN-Firmware (non-free-firmware)"
nonfree_firmware_sichern() {
    # deb822 (Debian 12/13: /etc/apt/sources.list.d/debian.sources)
    for f in /etc/apt/sources.list.d/*.sources; do
        [ -f "$f" ] || continue
        grep -q '^Components:.*non-free-firmware' "$f" && continue
        sed -i -E 's/^(Components:.*[^[:space:]])[[:space:]]*$/\1 non-free-firmware/' "$f" || true
    done
    # klassische sources.list
    for f in /etc/apt/sources.list /etc/apt/sources.list.d/*.list; do
        [ -f "$f" ] || continue
        grep -q 'non-free-firmware' "$f" && continue
        sed -i -E 's/^(deb(-src)?[[:space:]]+[^[:space:]]+[[:space:]]+[^[:space:]]+[[:space:]]+.*)$/\1 non-free-firmware/' "$f" || true
    done
}
nonfree_firmware_sichern
$APT update || echo "WARNUNG: apt update mit Fehlern"
for paket in firmware-linux-nonfree firmware-misc-nonfree; do
    dpkg-query -W -f='${Status}' "$paket" 2>/dev/null | grep -q 'install ok installed' && continue
    $APT install "$paket" || echo "  WARNUNG: $paket nicht installierbar (non-free-firmware in den Quellen?)"
done
if [ -d /lib/firmware ]; then
    echo "  Firmware-Dateien unter /lib/firmware: $(find /lib/firmware -type f 2>/dev/null | wc -l)"
fi
# Werks-WLAN (Wyse 3040: AzureWave AW-CM389MA, Marvell 88W8897, SDIO).  Die
# Firmware reist im Kit mit, weil firmware-misc-nonfree hier nicht ankam und
# ohne mrvl/sd8897_uapsta.bin kein mlan0 entsteht (Befund 21.12.: Karte auf dem
# SDIO-Bus sichtbar, Modul laedt, aber "firmware load failed -2").
mkdir -p /etc/modules-load.d 2>/dev/null || true
echo mwifiex_sdio > /etc/modules-load.d/fdc-wlan.conf 2>/dev/null || true
if [ -d /root/fdc-iso/firmware/mrvl ]; then
    install -d /lib/firmware/mrvl 2>/dev/null || true
    for FW in /root/fdc-iso/firmware/mrvl/*.bin; do
        [ -s "$FW" ] || continue
        ZIELFW="/lib/firmware/mrvl/$(basename "$FW")"
        if [ ! -s "$ZIELFW" ]; then
            cp "$FW" "$ZIELFW" && echo "  Firmware nachgezogen: $(basename "$FW")"
        fi
    done
fi
# Ein Treiber, der beim Boot OHNE Firmware geladen wurde, holt sie nicht von
# selbst nach: Modul einmal entladen und das Geraet neu anproben lassen.
for modul in rt2800usb rtl8xxxu rtw88_core rtw89_core mt7601u mt76x0u mt76x2u \
             brcmfmac ath9k_htc mwifiex_sdio mwifiex; do
    if lsmod 2>/dev/null | grep -q "^$modul "; then
        modprobe -r "$modul" 2>/dev/null && echo "  $modul neu geladen" || true
    fi
done
udevadm trigger --action=add --subsystem-match=usb 2>/dev/null || true
# Wyse 3040: die Werks-WLAN-Karte (AzureWave AW-CM389MA, Marvell 88W8897) sitzt
# im M.2-Steckplatz und spricht SDIO — sie taucht in keinem lspci/lsusb auf,
# sondern nur hier.  Ohne Modul/Firmware bleibt sie unsichtbar, und dann heisst
# es faelschlich "keine WLAN-Karte".
if [ -d /sys/bus/sdio/devices ]; then
    echo "  SDIO-Module (M.2-Steckplatz): $(ls /sys/bus/sdio/devices 2>/dev/null | tr '\n' ' ')"
fi
modprobe mwifiex_sdio 2>/dev/null && echo "  mwifiex_sdio geladen" || true
if command -v nmcli >/dev/null 2>&1; then
    nmcli -f DEVICE,TYPE,STATE device status 2>/dev/null | sed 's/^/  /' || true
fi


# --- 3. Basisinstallation aus GitLab (Fallback GitHub) ---------------------
schritt "Basisinstallation ziehen"
# Reihenfolge: mitgeliefertes Paket vom ISO → GitLab → GitHub.  Das ISO-Paket
# ist der Stand zum Build-Zeitpunkt und macht den ersten Start netzunabhängig;
# die beiden URLs ziehen neuere Stände nach.
QUELLEN="datei:/root/fdc-iso/paket.tar.gz
https://gitlab.pcq-online.com/BigMaQ/SSF-FIRMWARE/-/archive/main/SSF-FIRMWARE-main.tar.gz
https://github.com/BigMaQ/SSF-FIRMWARE/archive/refs/heads/main.tar.gz"
TMP=$(mktemp -d)
GEHOLT=""
for url in $QUELLEN; do
    echo "versuche: $url"
    if [ "${url#datei:}" != "$url" ]; then
        quelle="${url#datei:}"
        [ -s "$quelle" ] && cp "$quelle" "$TMP/pkg.tgz"
    else
        curl -fsSL --max-time 120 -o "$TMP/pkg.tgz" "$url"
    fi
    if [ -s "$TMP/pkg.tgz" ] && tar -tzf "$TMP/pkg.tgz" >/dev/null 2>&1; then
        GEHOLT="$url"
        break
    fi
    echo "  fehlgeschlagen"
done
if [ -z "$GEHOLT" ]; then
    echo "FEHLER: keine Quelle erreichbar (GitLab und GitHub)"
    rm -rf "$TMP"
    exit 1
fi
echo "Quelle: $GEHOLT"
tar -xzf "$TMP/pkg.tgz" -C "$TMP"
WURZEL=$(find "$TMP" -maxdepth 1 -mindepth 1 -type d | head -1)
# Im Firmware-Repo liegt der Client unter thinclient/ (so heißt auch der
# OTA-Ordner) — nicht im Wurzelverzeichnis des Repos.
CODE="$WURZEL/thinclient"
[ -d "$CODE/tools" ] || CODE="$WURZEL"
rm -rf /opt/fdc.alt
[ -d /opt/fdc ] && mv /opt/fdc /opt/fdc.alt
mkdir -p /opt/fdc
cp -r "$CODE/infra" "$CODE/tools" /opt/fdc/
cp "$CODE/wait-for-x.sh" "$CODE/serial-erzeugen.sh" /opt/fdc/ 2>/dev/null || true
if [ -s "$CODE/version.json" ]; then
    jq -r .version "$CODE/version.json" > /opt/fdc/VERSION 2>/dev/null || echo "0.0.0" > /opt/fdc/VERSION
elif [ -s "$CODE/VERSION" ]; then
    cp "$CODE/VERSION" /opt/fdc/VERSION
fi
cp /root/fdc-iso/firstboot.sh /opt/fdc/firstboot.sh
chmod 755 /opt/fdc/*.sh 2>/dev/null || true
# Units kommen vom ISO: die systemd-Dateien liegen im PRIVATEN FDC-Repo, das
# öffentliche Firmware-Repo trägt nur den Programmcode (thinclient/).
UNITS=/var/lib/fdc/units
rm -rf "$UNITS"; mkdir -p "$UNITS"
for DATEI in /root/fdc-iso/units/*.service; do
    [ -s "$DATEI" ] && cp "$DATEI" "$UNITS/"
done
[ -n "$(ls -A "$UNITS" 2>/dev/null)" ] || echo "WARNUNG: keine Units im ISO-Kit"
rm -rf "$TMP"
echo "installiert: $(cat /opt/fdc/VERSION 2>/dev/null || echo unbekannt)"

# --- 4. Dienste ------------------------------------------------------------
schritt "Dienste einrichten"
install -m 755 -d /etc/fdc
for DATEI in "$UNITS"/*.service; do
    [ -s "$DATEI" ] || continue
    install -m 644 "$DATEI" "/etc/systemd/system/$(basename "$DATEI")"
done
systemctl daemon-reload
# Seriennummer zuerst (das IDENT der anderen Dienste hängt daran) — das Skript
# kommt mit dem Paket, deshalb hier nochmal schreiben, diesmal aus /opt/fdc.
[ -x /opt/fdc/serial-erzeugen.sh ] && /opt/fdc/serial-erzeugen.sh /etc/fdc/serial
systemctl enable --now fdc-rechte.service 2>/dev/null || true
systemctl enable --now fdc-ident.service 2>/dev/null || true
# enable --now, nicht nur enable: frisch installiert läuft bis zum ersten Neustart
# sonst NICHTS davon — Auto-Power-off und OTA blieben stumm.
# Uhr-Dienst ist eigenständig (läuft bei jedem Start vor dem Agent)
systemctl enable --now fdc-clock.service 2>/dev/null || true

# Rechte in /etc/fdc: Installer schreibt als root, gespeichert wird als ssf.
# Idempotent — repariert auch Boxen, die von einer älteren Version kommen.
if [ -f /opt/fdc/tools/ota_update.py ]; then
    python3 /opt/fdc/tools/ota_update.py --rechte || true
fi
for dienst in fdc-agent fdc-panel fdc-poweroff fdc-ota fdc-wlan-setup; do
    systemctl enable --now "$dienst.service" 2>/dev/null || true
done
# fdc-wlan-setup läuft bewusst DAUERHAFT: der Wächter darin entscheidet selbst
# zwischen LAN / WLAN / Einrichtungs-AP.  Vorher wurde er hier abgeschaltet —
# Folge: Kabel gezogen, und es passierte nichts, obwohl die Box dann nur noch
# über den AP erreichbar wäre.

# Beacon-Modus: der Agent meldet sich, der Viewer zeigt den Einrichtungs-Hinweis
systemctl restart fdc-agent.service 2>/dev/null || systemctl start fdc-agent.service 2>/dev/null || true
systemctl restart fdc-panel.service 2>/dev/null || systemctl start fdc-panel.service 2>/dev/null || true

# --- 5. System-Updates -----------------------------------------------------
schritt "System-Updates"
$APT full-upgrade || echo "WARNUNG: full-upgrade mit Fehlern"
$APT autoremove -y >/dev/null 2>&1 || true

# --- 5b. OTA abwarten, bevor irgendetwas neu startet -----------------------
# fdc-ota.service wurde oben gestartet und schreibt /opt/fdc neu. Ein Neustart
# mitten in diesem Lauf schneidet die Dateiliste ab — genau so fehlten schon
# clock-fix.sh und timesyncd.conf, waehrend Tools und Units da waren.
schritt "OTA abwarten"
for _ in $(seq 1 60); do
    systemctl is-active --quiet fdc-ota.service || break
    sleep 5
done
systemctl is-active --quiet fdc-ota.service && echo "WARNUNG: OTA laeuft noch (5 min)"

# --- 5c. Vollstaendigkeit von /opt/fdc pruefen -----------------------------
# Waehrend der Einrichtung ist schon einmal eine Dateiliste halb geschrieben
# worden: clock-fix.sh und timesyncd.conf fehlten, waehrend Tools und Units da
# waren — Folge: fdc-clock startet mit 203/EXEC, die Uhr bleibt falsch.
# Das ISO-Kit liegt noch unter /root/fdc-iso, also von dort nachziehen.
schritt "Dateien in /opt/fdc pruefen"
for DATEI in clock-fix.sh timesyncd.conf wait-for-x.sh serial-erzeugen.sh firstboot.sh; do
    if [ ! -s "/opt/fdc/$DATEI" ] && [ -s "/root/fdc-iso/$DATEI" ]; then
        install -m 755 "/root/fdc-iso/$DATEI" "/opt/fdc/$DATEI" && echo "  nachgezogen: $DATEI"
    fi
done
for DATEI in infra/panel_stream.py tools/panel_viewer.py tools/panel_agent.py; do
    [ -s "/opt/fdc/$DATEI" ] || echo "  WARNUNG: /opt/fdc/$DATEI fehlt"
done
systemctl restart fdc-clock.service 2>/dev/null || true

# --- 5d. Dienste wirklich eingeschaltet? -----------------------------------
# Ein abgebrochener Erstlauf hat fdc-wlan-setup "disabled" zurueckgelassen: kein
# Einrichtungs-AP, kein Hotspot am Handy — und am Panel stand nur "no network".
# enable --now ist idempotent, kostet nichts und deckt genau diese Luecke.
schritt "Dienste pruefen"
for DIENST in fdc-agent fdc-panel fdc-ota fdc-poweroff fdc-wlan-setup fdc-clock fdc-rechte fdc-ident; do
    if ! systemctl is-enabled --quiet "$DIENST.service" 2>/dev/null; then
        echo "  $DIENST war aus — wird eingeschaltet"
        systemctl enable --now "$DIENST.service" 2>/dev/null || echo "  WARNUNG: $DIENST laesst sich nicht einschalten"
    fi
done

# --- 5e. Wyse 3040: Haenger beim Neustart/Abschalten wegnehmen --------------
# Befund 19./20.12.: Der Client bleibt nach dem Neustart im „Halb-Aus" stehen —
# System unten, Rechner an, Schirm schwarz, nur Netzschalter-Reset hilft.  Das
# ist ein bekannter Fehler der Cherry-Trail-Kisten (Dell Wyse 3040 / UP Board):
# die HSUART/DMA-Treiber (dw_dmac) haengen beim Herunter- und Hochfahren.
# Community-Loesung: dw_dmac blacklisten und `acpi=force` in die Kernelzeile.
# Muss VOR dem Neustart weiter unten passieren — sonst haengt die Kiste genau
# dort, und der Betankungsdialog sieht 100 % bei einem schwarzen Schirm.
schritt "Netzteil-Fix (Wyse 3040: kein Haenger bei Neustart/Abschalten)"
FIX_MARKE=/etc/fdc/.wyse-power-fix
if [ ! -e "$FIX_MARKE" ]; then
    mkdir -p /etc/modprobe.d
    cat > /etc/modprobe.d/fdc-wyse3040.conf <<'MODPROBE'
# Dell Wyse 3040 / Intel Cherry Trail: dw_dmac haengt bei shutdown/reboot
blacklist dw_dmac_core
install dw_dmac /bin/true
install dw_dmac_core /bin/true
MODPROBE
    if [ -f /etc/default/grub ]; then
        if ! grep -q 'acpi=force' /etc/default/grub; then
            cp /etc/default/grub /etc/default/grub.fdc-bak 2>/dev/null || true
            if grep -q '^GRUB_CMDLINE_LINUX_DEFAULT=' /etc/default/grub; then
                sed -i 's/^\(GRUB_CMDLINE_LINUX_DEFAULT="\)\(.*\)"/\1\2 acpi=force"/' /etc/default/grub
            else
                echo 'GRUB_CMDLINE_LINUX_DEFAULT="quiet acpi=force"' >> /etc/default/grub
            fi
        fi
    fi
    command -v update-initramfs >/dev/null 2>&1 && update-initramfs -u || true
    command -v update-grub >/dev/null 2>&1 && update-grub || true
    touch "$FIX_MARKE"
    echo "  dw_dmac blacklistet, acpi=force in der Kernelzeile"
else
    echo "  Netzteil-Fix war schon drin"
fi

# --- Neustart, der auch bei zickiger Firmware durchkommt --------------------
# Zweite Sicherung: falls doch etwas haengt, nicht auf den geordneten Shutdown
# warten.  Stufen: systemd (-ff, ohne Unit-Warten) -> Kernel-Neustart
# (reboot -f) -> SysRq-B.  Vorher sync, damit nichts auf der Strecke bleibt.
fdc_neustart() {
    sync; sync; sync
    if command -v systemctl >/dev/null 2>&1 && [ -d /run/systemd/system ]; then
        timeout 20 systemctl reboot --force --force >/dev/null 2>&1 || true
        sleep 5
    fi
    if command -v reboot >/dev/null 2>&1; then
        reboot -f >/dev/null 2>&1 || true
    elif [ -x /sbin/reboot ]; then
        /sbin/reboot -f >/dev/null 2>&1 || true
    fi
    sleep 5
    echo 1 > /proc/sys/kernel/sysrq 2>/dev/null || true
    echo b > /proc/sysrq-trigger 2>/dev/null || true
    echo "  WARNUNG: kein Neustart moeglich — Netzschalter nehmen" >&2
    sleep 60
}

# --- 6. Neustart, falls nötig (genau einmal) -------------------------------
schritt "Abschluss"
# Rueckmeldung an den FCC: Betankung fertig (100 %). Die Adresse legt der
# Installer in /etc/fdc/fcc-url ab (@SERVER@ aus dem Preseed).
# Der Bericht kann nur ankommen, solange der FCC sein Netzboot-Fenster offen
# hat.  Klappt es jetzt nicht (Dialog zu, FCC aus), bleibt ein Dienst zurueck,
# der es bei jedem weiteren Start erneut versucht — sonst steht die Maschine im
# FCC dauerhaft auf 90 %, obwohl sie laeuft (Befund 25.12.).
melde_fertig() {
    URL="$1"
    i=0
    while [ $i -lt 5 ]; do
        i=$((i + 1))
        if curl -fsS --max-time 8 "$URL/progress?step=fertig" >/dev/null 2>&1; then
            echo "  Rueckmeldung fertig an $URL abgesetzt (Versuch $i)"
            return 0
        fi
        echo "  Rueckmeldung fertig fehlgeschlagen (Versuch $i) — nochmal"
        sleep 3
    done
    return 1
}

melde_nachtrag_einrichten() {
    mkdir -p /etc/fdc
    cat > /usr/local/sbin/fdc-melden.sh <<'SKRIPT'
#!/bin/sh
# Holt die Betankungs-Rueckmeldung nach, sobald der FCC wieder zuhoert.
URL="$(cat /etc/fdc/fcc-url 2>/dev/null)"
[ -n "$URL" ] || exit 0
if curl -fsS --max-time 8 "$URL/progress?step=fertig" >/dev/null 2>&1; then
    echo "$(date '+%F %T') Nachtrag: Betankung fertig gemeldet"
    systemctl disable fdc-melden.service >/dev/null 2>&1
    rm -f /etc/systemd/system/fdc-melden.service /usr/local/sbin/fdc-melden.sh
    systemctl daemon-reload >/dev/null 2>&1
fi
SKRIPT
    chmod 0755 /usr/local/sbin/fdc-melden.sh
    cat > /etc/systemd/system/fdc-melden.service <<'UNIT'
[Unit]
Description=FDC Betankung: Rueckmeldung nachholen
After=network-online.target
Wants=network-online.target

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/fdc-melden.sh

[Install]
WantedBy=multi-user.target
UNIT
    systemctl daemon-reload >/dev/null 2>&1
    systemctl enable fdc-melden.service >/dev/null 2>&1
    systemctl start fdc-melden.service >/dev/null 2>&1
    echo "  Nachtrag: fdc-melden.service versucht die Rueckmeldung beim naechsten Start erneut"
}

if [ -s /etc/fdc/fcc-url ]; then
    FCC_URL="$(cat /etc/fdc/fcc-url)"
    if ! melde_fertig "$FCC_URL"; then
        melde_nachtrag_einrichten
    fi
fi

touch "$MARKER"
# reboot-required setzt nicht jedes Paket (beim Kernel-Upgrade fehlt sie oft) —
# deshalb zusätzlich prüfen, ob der laufende Kernel noch der neueste ist.
neuer_kernel() {
    installiert=$(dpkg-query -W -f '${Package}\n' 'linux-image-*-amd64' 2>/dev/null \
                  | sed -e 's/^linux-image-//' -e 's/-amd64$//' | sort -V | tail -1)
    [ -n "${installiert:-}" ] && [ "$installiert" != "$(uname -r)" ]
}
if [ -e /var/run/reboot-required ] || [ -e /run/reboot-required ] || neuer_kernel; then
    echo "Neustart nötig (Kernel: $(uname -r), installiert: $(dpkg-query -W -f '${Package}\n' 'linux-image-*-amd64' 2>/dev/null | sed -e 's/^linux-image-//' -e 's/-amd64$//' | sort -V | tail -1)) — jetzt"
    fdc_neustart
    exit 0
fi
echo "fertig ohne Neustart — Dienste laufen:"
systemctl is-active fdc-agent fdc-panel fdc-poweroff fdc-ota 2>&1
