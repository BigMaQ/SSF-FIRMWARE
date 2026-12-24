"""Sprache am Anzeige-Client: folgt dem FDC, wird lokal gecacht.

Markus' Vorgabe (15.11.): *„Die Sprache am Panel soll der Sprache am FDC folgen
(und cachen falls sie ohne FDC starten)"*.

Reihenfolge der Quellen:

1. **FDC-Beacon** — das FDC schickt alle 15 s ``FDC;NAME:…;LANG:de;`` nach
   UDP 5011. Der Agent hört mit und legt die Sprache ab.
2. **Cache** ``~/.fdc/lang`` (beschreibbar für ``ssf``) — gilt, wenn kein FDC da
   ist, und überlebt den Neustart (``/run`` und ``/tmp`` tun das nicht).
3. **Installationssprache** ``/etc/fdc/lang`` — schreibt der Installer aus der
   Sprachauswahl des Debian-Installers.
4. **``en``** — Default der Anleitung am Bildschirm.

Die Texte hier sind absichtlich klein gehalten: nur was ohne Tastatur am
Bildschirm stehen muss (kein Bild, Einrichtung nötig, WLAN-Setup läuft).
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Optional

#: Sprachen, die FDC und Panel gemeinsam können (Reihenfolge = Menü im Setup).
SPRACHEN = ("de", "en", "fr", "th")
STANDARD = "en"

#: Name fürs Panel-Setup (Mehrsprachig, englischer Name dahinter).
SPRACHNAMEN = {"de": "Deutsch", "en": "English", "fr": "Français", "th": "ไทย"}

#: Installer-Default (root, vom Preseed geschrieben).
INSTALL_DATEI = Path("/etc/fdc/lang")


#: Benutzer, dem der Viewer/Agent gehört — dort liegt der Cache.
DIENST_BENUTZER = "ssf"


def _heim() -> Path:
    """Heimatverzeichnis des Dienst-Benutzers (Cache liegt dort, nicht in /run).

    Wichtig: ``power_idle`` läuft als **root** und schreibt den Cache trotzdem
    in die Heimat von ``ssf`` — sonst liest der Viewer (als ``ssf``) an einer
    anderen Stelle als der Schreiber und die Sprache bliebe leer.
    """
    for kandidat in (Path("/home") / DIENST_BENUTZER,
                     Path(os.path.expanduser("~"))):
        if kandidat.is_dir():
            return kandidat
    return Path(os.path.expanduser("~"))


def cache_datei() -> Path:
    return _heim() / ".fdc" / "lang"


# --------------------------------------------------------------------------- Texte
TEXTE: dict[str, dict[str, str]] = {
    "de": {
        "ota_aktualisiert": "aktualisiert auf {version}",
        "ota_zurueckgerollt": "Neustart fehlgeschlagen — zurückgerollt",
        "warte_erstes_bild": "warte auf erstes Bild …",
        "kein_bild_seit": "seit {s} s kein Bild",
        "engine_frage": "Panel in der Engine vorhanden?",
        "keine_daten": "{panel} — keine Daten",
        "unavail": "SYSTEMS UNAVAIL",
        "splash_titel": "Panel noch nicht eingerichtet",
        "splash_text": "Bitte dieses Panel im FDC einrichten:",
        "splash_weg": "Extras → Anzeige-Clients …",
        "splash_ip": "Adresse: {ip}",
        "splash_sprache": "Sprache: {sprache}",
        "wlan_titel": "WLAN einrichten",
        "wlan_text": "Kein Netzwerkkabel gefunden. Mit dem Handy verbinden:",
        "wlan_netz": "WLAN: {ssid}",
        "wlan_url": "Seite öffnen: {url}",
        "diag_titel": "Panel - Diag",
        "status_fehler": "FEHLER",
        "status_warnung": "WARNUNG",
        "status_ok": "OK",
        "diag_hinweis": "Bitte diese Angaben an den Support",
        "diag_warnband": "Diag: {text}",
        "prob_kein_netz": "Kein Netz (weder LAN noch WLAN)",
        "prob_kein_fdc": "Kein FDC-Beacon - FDC laeuft nicht oder anderes Netz",
        "power_einrichtung_laeuft": "Einrichtung laeuft — Neustart gesperrt, bitte warten (Log: /var/lib/fdc/firstboot.log)",
        "power_update_laeuft": "Update laeuft — Neustart gesperrt, bitte warten",
        "ol_gesperrt": "Abschalten gesperrt",
        "ol_ram": "Speicher",
        "ol_disk": "SSD belegt",
        "ol_poweroff": "Auto Power-Off",
        "ol_triggered": "Ausgeloest",
        "ol_off": "aus",
        "ol_on": "an",
        "sd_shutdown": "Wird heruntergefahren",
        "sd_reboot": "Wird neu gestartet",
        "sd_reason": "Grund",
        "sd_by_fdc": "Auftrag vom FDC",
        "sd_by_button": "Power-Knopf",
        "sd_by_auto": "Auto-Abschaltung",
        "sd_by_os": "OS-Update",
        "sd_by_unknown": "Unbekannt",
        "sd_dont": "Bitte nicht ausschalten",
        "sd_blocked": "Gesperrt",
        "ol_updates": "Updates",
        "ol_upd_os": "OS-Auto-Update",
        "ol_upd_fw": "FW-Auto-Update",
        "ol_upd_pakete": "OS-Pakete offen",
        "pw_firstsetup": "Ersteinrichtung laeuft — bitte warten",
        "pw_os": "OS-Update laeuft — bitte warten",
        "pw_fw": "Firmware-Update laeuft — bitte warten",
        "pw_gesperrt": "Abschalten gerade nicht moeglich — bitte warten",
        "ol_lang": "Sprache",
        "ol_fdc_ip": "Sim/FDC-Adresse (zuletzt)",
        "ol_subnet": "Subnetz",
        "ol_same": "Gleich",
        "ol_diff": "Anders (VLAN!)",
        "ol_net": "Netzwerk",
        "ol_client": "Client",
        "ol_fdcsim": "FDC/Sim",
        "ol_perf": "Performance",
        "ol_cpu": "CPU-Last",
        "ol_gaps": "Bildluecken",
        "ol_beacon": "FDC-Beacon (UDP)",
        "ol_contact": "FDC-Kontakt (Agent)",
        "ol_titel": "Info (STRG+I)",
        "ol_hostname": "Hostname",
        "ol_name": "Name",
        "ol_ip": "IP",
        "ol_network": "Netz",
        "ol_panels": "Panels gebunden",
        "ol_panels_image": "Panels mit Bild",
        "ol_stream": "Bilddatenstrom",
        "ol_engine": "Engine",
        "ol_version": "Version",
        "ol_rate": "Bildrate",
        "ol_traffic": "Netzverkehr (RX/TX)",
        "ol_image_data": "Bilddaten",
        "ol_per_image": "kB/Bild",
        "ol_until": "Overlay-Timeout",
        "ol_duration": "Dauer",
        "ol_seconds": "s",
        "ol_active": "laeuft",
        "ol_broken": "gestoert",
        "ol_unknown": "unbekannt",
        "prob_beacon_alt": "Letzter FDC-Beacon {sekunden} s alt",
        "prob_module": "Fehlende Bausteine: {liste}",
        "prob_rechte": "Keine Schreibrechte: {pfad}",
        "prob_uhr": "Uhrzeit vor Build-Datum ({jetzt} < {build})",
        "diag_ip": "IP",
        "diag_network": "Netzwerk",
        "diag_connection": "Verbindung",
        "diag_stream": "Stream",
        "diag_stream_active": "Stream Aktiv",
        "diag_component_version": "Komponenten-Version",
        "diag_build": "Build-Datum",
        "diag_wert_ok": "Okay",
        "diag_wert_error": "FEHLER",
        "diag_wert_complete": "vollstaendig",
        "diag_wert_connected": "verbunden",
        "diag_wert_no_fdc": "kein FDC",
        "diag_wert_yes": "Ja",
        "diag_wert_no": "Nein",
        "diag_wert_none": "keins",
        "diag_wert_missing": "Fehlt: {liste}",
        "diag_wert_stale": "veraltet ({sekunden} s)",
        "diag_installation": "Installation",
        "diag_permissions": "Berechtigungen",
        "diag_clock": "Uhrzeit",
    },
    "en": {
        "ota_aktualisiert": "updated to {version}",
        "ota_zurueckgerollt": "restart failed — rolled back",
        "warte_erstes_bild": "waiting for first frame …",
        "kein_bild_seit": "no frame for {s} s",
        "engine_frage": "Panel present in the engine?",
        "keine_daten": "{panel} — no data",
        "unavail": "SYSTEMS UNAVAIL",
        "splash_titel": "Panel not configured yet",
        "splash_text": "Please set up this panel in the FDC:",
        "splash_weg": "Extras → Display clients …",
        "splash_ip": "Address: {ip}",
        "splash_sprache": "Language: {sprache}",
        "wlan_titel": "Set up Wi-Fi",
        "wlan_text": "No network cable found. Connect with your phone:",
        "wlan_netz": "Network: {ssid}",
        "wlan_url": "Open page: {url}",
        "diag_titel": "Panel - Diag",
        "status_fehler": "ERROR",
        "status_warnung": "WARNING",
        "status_ok": "OK",
        "diag_hinweis": "Please report these details",
        "diag_warnband": "Diag: {text}",
        "prob_kein_netz": "No network (neither LAN nor WiFi)",
        "prob_kein_fdc": "No FDC beacon - FDC down or different network",
        "power_einrichtung_laeuft": "Setup in progress — power off blocked, please wait (log: /var/lib/fdc/firstboot.log)",
        "power_update_laeuft": "Update in progress — power off blocked, please wait",
        "ol_gesperrt": "Power off blocked",
        "ol_ram": "Memory",
        "ol_disk": "SSD used",
        "ol_poweroff": "Auto power off",
        "ol_triggered": "Triggered",
        "ol_off": "off",
        "ol_on": "on",
        "sd_shutdown": "Shutting down",
        "sd_reboot": "Restarting",
        "sd_reason": "Reason",
        "sd_by_fdc": "FDC request",
        "sd_by_button": "Power button",
        "sd_by_auto": "Auto shutdown",
        "sd_by_os": "OS update",
        "sd_by_unknown": "Unknown",
        "sd_dont": "Please do not power off",
        "sd_blocked": "Blocked",
        "ol_updates": "Updates",
        "ol_upd_os": "OS auto update",
        "ol_upd_fw": "FW auto update",
        "ol_upd_pakete": "OS packages pending",
        "pw_firstsetup": "Initial setup running — please wait",
        "pw_os": "OS update running — please wait",
        "pw_fw": "Firmware update running — please wait",
        "pw_gesperrt": "Power off not possible right now — please wait",
        "ol_lang": "Language",
        "ol_fdc_ip": "Sim/FDC address (last known)",
        "ol_subnet": "Subnet",
        "ol_same": "Same",
        "ol_diff": "Different (VLAN!)",
        "ol_net": "Network",
        "ol_client": "Client",
        "ol_fdcsim": "FDC/Sim",
        "ol_perf": "Performance",
        "ol_cpu": "CPU load",
        "ol_gaps": "Frame gaps",
        "ol_beacon": "FDC beacon (UDP)",
        "ol_contact": "FDC contact (agent)",
        "ol_titel": "Info (Ctrl+I)",
        "ol_hostname": "Hostname",
        "ol_name": "Name",
        "ol_ip": "IP",
        "ol_network": "Network",
        "ol_panels": "Bound panels",
        "ol_panels_image": "Panels with image",
        "ol_stream": "Video stream",
        "ol_engine": "Engine",
        "ol_version": "Version",
        "ol_rate": "Frame rate",
        "ol_traffic": "Network traffic (RX/TX)",
        "ol_image_data": "Image data",
        "ol_per_image": "kB/frame",
        "ol_until": "Overlay timeout",
        "ol_duration": "Duration",
        "ol_seconds": "s",
        "ol_active": "running",
        "ol_broken": "faulted",
        "ol_unknown": "unknown",
        "prob_beacon_alt": "Last FDC beacon {sekunden} s ago",
        "prob_module": "Missing components: {liste}",
        "prob_rechte": "No write permission: {pfad}",
        "prob_uhr": "Clock before build date ({jetzt} < {build})",
        "diag_ip": "IP",
        "diag_network": "Network",
        "diag_connection": "Connection",
        "diag_stream": "Stream",
        "diag_stream_active": "Stream Active",
        "diag_component_version": "Component Version",
        "diag_build": "Build date",
        "diag_wert_ok": "Okay",
        "diag_wert_error": "ERROR",
        "diag_wert_complete": "complete",
        "diag_wert_connected": "connected",
        "diag_wert_no_fdc": "no FDC",
        "diag_wert_yes": "Yes",
        "diag_wert_no": "No",
        "diag_wert_none": "none",
        "diag_wert_missing": "Missing: {liste}",
        "diag_wert_stale": "stale ({sekunden} s)",
        "diag_installation": "Installation",
        "diag_permissions": "Permissions",
        "diag_clock": "Clock",
    },
    "fr": {
        "ota_aktualisiert": "mis à jour vers {version}",
        "ota_zurueckgerollt": "redémarrage échoué — retour arrière effectué",
        "warte_erstes_bild": "en attente de la première image …",
        "kein_bild_seit": "aucune image depuis {s} s",
        "engine_frage": "Panneau présent dans l'engine ?",
        "keine_daten": "{panel} — aucune donnée",
        "unavail": "SYSTEMS UNAVAIL",
        "splash_titel": "Panneau pas encore configuré",
        "splash_text": "Veuillez configurer ce panneau dans le FDC :",
        "splash_weg": "Extras → Clients d'affichage …",
        "splash_ip": "Adresse : {ip}",
        "splash_sprache": "Langue : {sprache}",
        "wlan_titel": "Configurer le Wi-Fi",
        "wlan_text": "Aucun câble réseau détecté. Connectez-vous avec le téléphone :",
        "wlan_netz": "Réseau : {ssid}",
        "wlan_url": "Ouvrir la page : {url}",
        "diag_titel": "Panel - Diag",
        "status_fehler": "ERREUR",
        "status_warnung": "ATTENTION",
        "status_ok": "OK",
        "diag_hinweis": "Merci de signaler ces informations",
        "diag_warnband": "Diag : {text}",
        "prob_kein_netz": "Pas de réseau (ni LAN ni WiFi)",
        "prob_kein_fdc": "Aucune balise FDC - FDC arrêté ou autre réseau",
        "power_einrichtung_laeuft": "Installation en cours — arret bloque, veuillez patienter (journal : /var/lib/fdc/firstboot.log)",
        "power_update_laeuft": "Mise a jour en cours — arret bloque, veuillez patienter",
        "ol_gesperrt": "Arret bloque",
        "ol_ram": "Memoire",
        "ol_disk": "SSD utilise",
        "ol_poweroff": "Arret auto",
        "ol_triggered": "Declenche",
        "ol_off": "desactive",
        "ol_on": "active",
        "sd_shutdown": "Arret en cours",
        "sd_reboot": "Redemarrage",
        "sd_reason": "Raison",
        "sd_by_fdc": "Demande FDC",
        "sd_by_button": "Bouton marche",
        "sd_by_auto": "Arret auto",
        "sd_by_os": "Mise a jour OS",
        "sd_by_unknown": "Inconnu",
        "sd_dont": "Ne pas eteindre",
        "sd_blocked": "Bloque",
        "ol_updates": "Mises a jour",
        "ol_upd_os": "MAJ OS auto",
        "ol_upd_fw": "MAJ FW auto",
        "ol_upd_pakete": "Paquets OS en attente",
        "pw_firstsetup": "Installation initiale en cours — patientez",
        "pw_os": "Mise a jour OS en cours — patientez",
        "pw_fw": "Mise a jour firmware en cours — patientez",
        "pw_gesperrt": "Arret impossible pour le moment — patientez",
        "ol_lang": "Langue",
        "ol_fdc_ip": "Adresse sim/FDC (derniere connue)",
        "ol_subnet": "Sous-reseau",
        "ol_same": "Identique",
        "ol_diff": "Different (VLAN !)",
        "ol_net": "Reseau",
        "ol_client": "Client",
        "ol_fdcsim": "FDC/Sim",
        "ol_perf": "Performance",
        "ol_cpu": "Charge CPU",
        "ol_gaps": "Trous d image",
        "ol_beacon": "Balise FDC (UDP)",
        "ol_contact": "Contact FDC (agent)",
        "ol_titel": "Infos (Ctrl+I)",
        "ol_hostname": "Nom d hote",
        "ol_name": "Nom",
        "ol_ip": "IP",
        "ol_network": "Reseau",
        "ol_panels": "Panneaux lies",
        "ol_panels_image": "Panneaux avec image",
        "ol_stream": "Flux video",
        "ol_engine": "Engine",
        "ol_version": "Version",
        "ol_rate": "Cadence d images",
        "ol_traffic": "Trafic reseau (RX/TX)",
        "ol_image_data": "Donnees image",
        "ol_per_image": "ko/image",
        "ol_until": "Timeout overlay",
        "ol_duration": "Duree",
        "ol_seconds": "s",
        "ol_active": "actif",
        "ol_broken": "perturbe",
        "ol_unknown": "inconnu",
        "prob_beacon_alt": "Dernière balise FDC il y a {sekunden} s",
        "prob_module": "Composants manquants : {liste}",
        "prob_rechte": "Pas de droit d'écriture : {pfad}",
        "prob_uhr": "Heure antérieure à la date de build ({jetzt} < {build})",
        "diag_ip": "IP",
        "diag_network": "Réseau",
        "diag_connection": "Connexion",
        "diag_stream": "Flux",
        "diag_stream_active": "Flux actif",
        "diag_component_version": "Version du composant",
        "diag_build": "Date de build",
        "diag_wert_ok": "OK",
        "diag_wert_error": "ERREUR",
        "diag_wert_complete": "complet",
        "diag_wert_connected": "connecte",
        "diag_wert_no_fdc": "pas de FDC",
        "diag_wert_yes": "Oui",
        "diag_wert_no": "Non",
        "diag_wert_none": "aucun",
        "diag_wert_missing": "Manquant : {liste}",
        "diag_wert_stale": "perime ({sekunden} s)",
        "diag_installation": "Installation",
        "diag_permissions": "Droits",
        "diag_clock": "Heure",
    },
    "th": {
        "ota_aktualisiert": "อัปเดตเป็น {version} แล้ว",
        "ota_zurueckgerollt": "รีสตาร์ทไม่สำเร็จ — ย้อนกลับแล้ว",
        "warte_erstes_bild": "กำลังรอภาพแรก …",
        "kein_bild_seit": "ไม่มีภาพมา {s} วินาที",
        "engine_frage": "มีแผงนี้ในเอนจินหรือไม่?",
        "keine_daten": "{panel} — ไม่มีข้อมูล",
        "unavail": "SYSTEMS UNAVAIL",
        "splash_titel": "ยังไม่ได้ตั้งค่าแผงนี้",
        "splash_text": "กรุณาตั้งค่าแผงนี้ใน FDC:",
        "splash_weg": "Extras → Display clients …",
        "splash_ip": "ที่อยู่: {ip}",
        "splash_sprache": "ภาษา: {sprache}",
        "wlan_titel": "ตั้งค่าไวไฟ",
        "wlan_text": "ไม่พบสายเครือข่าย เชื่อมต่อด้วยโทรศัพท์:",
        "wlan_netz": "เครือข่าย: {ssid}",
        "wlan_url": "เปิดหน้า: {url}",
        "diag_titel": "Panel - Diag",
        "status_fehler": "ผิดพลาด",
        "status_warnung": "คำเตือน",
        "status_ok": "ปกติ",
        "diag_hinweis": "กรุณาแจ้งข้อมูลนี้",
        "diag_warnband": "Diag: {text}",
        "prob_kein_netz": "ไม่มีเครือข่าย (ทั้ง LAN และ WiFi)",
        "prob_kein_fdc": "ไม่พบสัญญาณ FDC - FDC ไม่ทำงานหรืออยู่คนละเครือข่าย",
        "power_einrichtung_laeuft": "กำลังตั้งค่า — ปิดเครื่องถูกระงับ กรุณารอ (บันทึก: /var/lib/fdc/firstboot.log)",
        "power_update_laeuft": "กำลังอัปเดต — ปิดเครื่องถูกระงับ กรุณารอ",
        "ol_gesperrt": "ปิดเครื่องถูกระงับ",
        "ol_ram": "หน่วยความจำ",
        "ol_disk": "พื้นที่ SSD ใช้ไป",
        "ol_poweroff": "ปิดเครื่องอัตโนมัติ",
        "ol_triggered": "ทำงานแล้ว",
        "ol_off": "ปิด",
        "ol_on": "เปิด",
        "sd_shutdown": "กำลังปิดเครื่อง",
        "sd_reboot": "กำลังรีสตาร์ท",
        "sd_reason": "เหตุผล",
        "sd_by_fdc": "คำสั่งจาก FDC",
        "sd_by_button": "ปุ่มเปิดปิด",
        "sd_by_auto": "ปิดอัตโนมัติ",
        "sd_by_os": "อัปเดต OS",
        "sd_by_unknown": "ไม่ทราบ",
        "sd_dont": "กรุณาอย่าปิดเครื่อง",
        "sd_blocked": "ถูกระงับ",
        "ol_updates": "อัปเดต",
        "ol_upd_os": "อัปเดต OS อัตโนมัติ",
        "ol_upd_fw": "อัปเดต FW อัตโนมัติ",
        "ol_upd_pakete": "แพ็กเกจ OS ค้างอยู่",
        "pw_firstsetup": "กำลังตั้งค่าครั้งแรก — กรุณารอ",
        "pw_os": "กำลังอัปเดต OS — กรุณารอ",
        "pw_fw": "กำลังอัปเดตเฟิร์มแวร์ — กรุณารอ",
        "pw_gesperrt": "ยังปิดเครื่องไม่ได้ — กรุณารอ",
        "ol_lang": "ภาษา",
        "ol_fdc_ip": "ที่อยู่ Sim/FDC (ล่าสุด)",
        "ol_subnet": "ซับเน็ต",
        "ol_same": "เหมือนกัน",
        "ol_diff": "ต่างกัน (VLAN!)",
        "ol_net": "เครือข่าย",
        "ol_client": "ไคลเอนต์",
        "ol_fdcsim": "FDC/Sim",
        "ol_perf": "ประสิทธิภาพ",
        "ol_cpu": "โหลด CPU",
        "ol_gaps": "ช่องว่างภาพ",
        "ol_beacon": "บีคอน FDC (UDP)",
        "ol_contact": "การติดต่อ FDC (เอเจนต์)",
        "ol_titel": "ข้อมูล (Ctrl+I)",
        "ol_hostname": "ชื่อโฮสต์",
        "ol_name": "ชื่อ",
        "ol_ip": "IP",
        "ol_network": "เครือข่าย",
        "ol_panels": "แผงที่ผูกไว้",
        "ol_panels_image": "แผงที่มีภาพ",
        "ol_stream": "สตรีมภาพ",
        "ol_engine": "เอนจิน",
        "ol_version": "เวอร์ชัน",
        "ol_rate": "อัตราเฟรม",
        "ol_traffic": "การรับส่งข้อมูล (RX/TX)",
        "ol_image_data": "ข้อมูลภาพ",
        "ol_per_image": "kB/ภาพ",
        "ol_until": "เวลาหมดของโอเวอร์เลย์",
        "ol_duration": "ระยะเวลา",
        "ol_seconds": "วินาที",
        "ol_active": "ทำงาน",
        "ol_broken": "ขัดข้อง",
        "ol_unknown": "ไม่ทราบ",
        "prob_beacon_alt": "สัญญาณ FDC ล่าสุด {sekunden} วินาทีที่แล้ว",
        "prob_module": "ขาดคอมโพเนนต์: {liste}",
        "prob_rechte": "ไม่มีสิทธิ์เขียน: {pfad}",
        "prob_uhr": "เวลาเร็วกว่าวันที่สร้าง ({jetzt} < {build})",
        "diag_ip": "ไอพี",
        "diag_network": "เครือข่าย",
        "diag_connection": "การเชื่อมต่อ",
        "diag_stream": "สตรีม",
        "diag_stream_active": "สตรีมทำงาน",
        "diag_component_version": "เวอร์ชันคอมโพเนนต์",
        "diag_build": "วันที่สร้าง",
        "diag_wert_ok": "ปกติ",
        "diag_wert_error": "ผิดพลาด",
        "diag_wert_complete": "ครบถ้วน",
        "diag_wert_connected": "เชื่อมต่อแล้ว",
        "diag_wert_no_fdc": "ไม่พบ FDC",
        "diag_wert_yes": "ใช่",
        "diag_wert_no": "ไม่",
        "diag_wert_none": "ไม่มี",
        "diag_wert_missing": "ขาด: {liste}",
        "diag_wert_stale": "เก่า ({sekunden} วินาที)",
        "diag_installation": "การติดตั้ง",
        "diag_permissions": "สิทธิ์การใช้งาน",
        "diag_clock": "เวลา",
    },
}


# --------------------------------------------------------------------------- Dateien
def _erste_zeile(pfad: Path) -> str:
    try:
        text = pfad.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return ""
    return text.splitlines()[0].strip().lower() if text else ""


def sprache_pruefen(wert: object) -> str:
    """``DE``, ``de-DE``, ``de_DE.UTF-8`` → ``de``; Unbekanntes → ``""``."""
    roh = str(wert or "").strip().lower().replace("-", "_")
    if not roh:
        return ""
    kurz = roh.split("_")[0]
    if kurz in SPRACHEN:
        return kurz
    if kurz.startswith("th"):
        return "th"
    return ""


def cache_lesen(datei: Optional[Path | str] = None) -> str:
    ziel = Path(datei) if datei is not None else cache_datei()
    return sprache_pruefen(_erste_zeile(ziel))


def cache_schreiben(sprache: str, datei: Optional[Path | str] = None) -> str:
    """Sprache merken (nur für ``ssf`` beschreibbar, nicht in /run)."""
    code = sprache_pruefen(sprache) or STANDARD
    ziel = Path(datei) if datei is not None else cache_datei()
    try:
        ziel.parent.mkdir(parents=True, exist_ok=True)
        ziel.write_text(code + "\n", encoding="utf-8")
        os.chmod(ziel, 0o644)
    except OSError:
        return code
    # root schreibt in die Heimat von ssf: Rechte mitgeben, sonst kommt der
    # Viewer später nicht mehr dran (oder nicht mehr weg davon).
    if hasattr(os, "geteuid") and os.geteuid() == 0:
        try:
            import pwd
            eintrag = pwd.getpwnam(DIENST_BENUTZER)
            os.chown(ziel.parent, eintrag.pw_uid, eintrag.pw_gid)
            os.chown(ziel, eintrag.pw_uid, eintrag.pw_gid)
        except (KeyError, OSError):
            pass
    return code


def install_sprache(datei: Optional[Path | str] = None) -> str:
    ziel = Path(datei) if datei is not None else INSTALL_DATEI
    return sprache_pruefen(_erste_zeile(ziel))


def sprache(geraet: Optional[dict] = None,
            cache: Optional[Path | str] = None,
            install: Optional[Path | str] = None) -> str:
    """Aktive Sprache: Geräteeintrag → Cache → Installer → ``en``."""
    if isinstance(geraet, dict):
        aus_geraet = sprache_pruefen(geraet.get("lang") or geraet.get("language"))
        if aus_geraet:
            return aus_geraet
    return (cache_lesen(cache) or install_sprache(install) or STANDARD)


def text(schluessel: str, sprache_code: Optional[str] = None,
         geraet: Optional[dict] = None, **werte: object) -> str:
    """Text in der aktiven Sprache (fehlender Schlüssel ⇒ Englisch ⇒ Schlüssel)."""
    code = sprache_pruefen(sprache_code) or sprache(geraet)
    satz = (TEXTE.get(code, {}).get(schluessel)
            or TEXTE[STANDARD].get(schluessel)
            or schluessel)
    if werte:
        try:
            return satz.format(**werte)
        except (KeyError, IndexError, ValueError):
            return satz
    return satz


# --------------------------------------------------------------------------- Beacon
def aus_beacon(text_: str) -> str:
    """``FDC;NAME:x;ZEIT:1;LANG:de;`` → ``de`` (leer, wenn nicht drin)."""
    for teil in str(text_ or "").replace("\n", ";").split(";"):
        schluessel, _, wert = teil.partition(":")
        if schluessel.strip().upper() == "LANG":
            return sprache_pruefen(wert)
    return ""


def beacon_text(sprache_code: str) -> str:
    """Sprach-Teil für den FDC-Beacon (``LANG:de;``)."""
    code = sprache_pruefen(sprache_code)
    return f"LANG:{code};" if code else ""


def als_dict(sprache_code: Optional[str] = None) -> dict:
    """Kurzfassung für ``/status`` (Sprache + Beschriftung)."""
    code = sprache_pruefen(sprache_code) or sprache()
    return {"sprache": code, "sprachname": SPRACHNAMEN.get(code, code),
            "sprachen": list(SPRACHEN)}


if __name__ == "__main__":                     # kleine Prüfung auf der Box
    print(json.dumps({**als_dict(), "cache": str(cache_datei()),
                      "install": str(INSTALL_DATEI)}, ensure_ascii=False, indent=2))
