<# 
.SYNOPSIS
    SSF Firmware Build & Version Manager
.DESCRIPTION
    Kompiliert .INO Firmware via Arduino CLI und deployed .HEX Dateien.
    Gehoert in den FIRMWARE-Ordner (nicht FDC).
.PARAMETER Build
    Build aller Panels (oder eines mit -Panel).
.PARAMETER CheckVersion
    Nur Versionen anzeigen - kein Build.
.PARAMETER Status
    Prueft ob Builds ausstehen (Exit 0=aktuell, 1=Build noetig).
.PARAMETER Panel
    Nur ein bestimmtes Panel builden/checken (z.B. -Panel RMP).
.PARAMETER Git
    Nach erfolgreichem Build Git commit + push (mit Bestaetigung).
.PARAMETER AddPanel
    Neue .INO-Dateien im Source-Ordner erkennen und zum Build-System hinzufuegen.
    Erkennt auch PlatformIO-Projekte (Ordner mit platformio.ini, z.B. ISIS).
.PARAMETER Rebuild
    Alle Panels (oder eines mit -Panel) neu builden und bestehende HEX/BIN
    mit gleicher Versionsnummer ueberschreiben (fuer Tests/Kleinigkeiten).
.EXAMPLE
    .\fwbuild.ps1 -Build -Git         # Build + Git commit/push
    .\fwbuild.ps1 -Build -Panel ACP   # Nur ACP builden
    .\fwbuild.ps1 -Build -Panel ISIS  # Nur ISIS builden (PlatformIO, ESP32-S3)
    .\fwbuild.ps1 -Rebuild             # Alles rebuilden (ueberschreibt)
    .\fwbuild.ps1 -Rebuild -Panel RMP # Nur RMP rebuilden
    .\fwbuild.ps1 -CheckVersion        # Version-Check
    .\fwbuild.ps1 -Status              # Build-Status pruefen
    .\fwbuild.ps1                      # Diese Hilfe anzeigen
#>

param(
    [switch]$Build,
    [switch]$CheckVersion,
    [switch]$Status,
    [switch]$Git,
    [switch]$Ota,
    [string]$OtaVersion = "",
    [string]$OtaHinweis = "",
    [switch]$AddPanel,
    [switch]$Rebuild,
    [string]$Panel = ""
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$FirmwareDir = $ScriptDir
# Dieser Ordner IST das Repo SSF-FIRMWARE — die Anzeige-Clients holen ihr OTA
# aus thinclient\... Die Quellen dazu liegen im FDC-Baum nebenan.
$FdcDir      = Join-Path (Split-Path -Parent $ScriptDir) "FDC"
$SourceDir   = "$FirmwareDir\source"
$ArduinoCli  = "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"

# Panel definitions
$Panels = @(
    @{Key="RMP";    InoName="RMP";    FlatFile="RMP.ino";        OutDir="rmp";       Fqbn="arduino:avr:micro"},
    @{Key="ACP";    InoName="ACP";    FlatFile="ACP.ino";        OutDir="acp";       Fqbn="arduino:avr:micro"},
    @{Key="ATC";    InoName="ATC";    FlatFile="ATC.ino";        OutDir="atc";       Fqbn="arduino:avr:micro"},
    @{Key="ECAM";   InoName="ECAM";   FlatFile="ECAM.ino";       OutDir="ecam";      Fqbn="arduino:avr:micro"},
    @{Key="MIP";    InoName="MIP";    FlatFile="MIP.ino";        OutDir="mip";       Fqbn="arduino:avr:mega:cpu=atmega2560"},
    @{Key="RUD";    InoName="RUD";    FlatFile="RUD.ino";        OutDir="rud";       Fqbn="arduino:avr:micro"},
    @{Key="TILLER"; InoName="TILLER"; FlatFile="Tiller_CPT.ino"; OutDir="tiller";    Fqbn="arduino:avr:micro"},
    @{Key="HYDPRS"; InoName="HYDPRS"; FlatFile="accu_press.ino"; OutDir="accupress"; Fqbn="arduino:avr:micro"},
    @{Key="DOOR";   InoName="DOOR";   FlatFile="CPT_DOOR.ino";    OutDir="door";      Fqbn="arduino:avr:micro"},
    @{Key="OHP_PRI"; InoName="OHP_PRI"; FlatFile="OHP_PRI.INO";   OutDir="ohp_pri";  Fqbn="arduino:avr:mega:cpu=atmega2560"},
    @{Key="OHP_SEC"; InoName="OHP_SEC"; FlatFile="OHP_SEC.INO";   OutDir="ohp_sec";  Fqbn="arduino:avr:mega:cpu=atmega2560"},
    @{Key="WXR";    InoName="WXR";    FlatFile="WXR.ino";        OutDir="wxr";       Fqbn="arduino:avr:micro"}
)

# ═══════════════════════ PlatformIO panels (IP/ESP32) ═══════════════════════
# A panel whose source folder contains a platformio.ini is built with
# "pio run -e <env>" instead of the Arduino CLI, and its output is a .bin
# (instead of a .hex).  Additive - the AVR panels above are untouched.
# Version is read from source\<Folder>\version.txt.
# --- PIO-INSERT-POINT : Add-NewPanel inserts further PlatformIO panels above this line ---
$Panels += @{Key="ISIS"; InoName="isis"; FlatFile=""; OutDir="isis"; Fqbn="platformio"; Pio="esp32s3"; VerMacro="ISIS_FW_VERSION"}

# ═══════════════════════ 1. SYNC ═══════════════════════
function Sync-SketchFolders {
    Write-Host "=== Syncing sketch folders ===" -ForegroundColor Cyan
    foreach ($p in $Panels) {
        # PlatformIO panels have no .ino to sync - platformio.ini is the project file
        if ($p.Pio) {
            Write-Host "  . $($p.Key) (PlatformIO) - no sync" -ForegroundColor DarkGray
            continue
        }
        $srcFile   = Join-Path $SourceDir $p.FlatFile
        $sketchDir = Join-Path $SourceDir $p.InoName
        $destFile  = Join-Path $sketchDir "$($p.InoName).ino"

        if (-not (Test-Path $srcFile)) {
            Write-Host "  X MISSING: $srcFile" -ForegroundColor Red
            continue
        }
        if (-not (Test-Path $sketchDir)) {
            New-Item -ItemType Directory -Path $sketchDir -Force | Out-Null
        }

        $srcHash  = (Get-FileHash $srcFile -Algorithm MD5).Hash
        $destHash = ""
        if (Test-Path $destFile) { $destHash = (Get-FileHash $destFile -Algorithm MD5).Hash }
        
        if ($srcHash -ne $destHash) {
            # Schutz: die flache Datei ist die SSOT und ueberschreibt den Sketch-Ordner.
            # Steht der Ordner auf einer NEUEREN Version als die flache Datei, wuerde der
            # Sync echte Arbeit vernichten (18.12.2026: RMP-2.0-Quelle im Ordner mit der
            # alten 1.7-Flachdatei ueberschrieben, danach wurde 1.7 gebaut/gepusht).
            $vFlat = Get-InoVersion $srcFile
            $vDest = Get-InoVersion $destFile
            $neu = $false
            try { $neu = ([version]$vDest) -gt ([version]$vFlat) } catch { $neu = $false }
            if ($neu) {
                Write-Host "  ! $($p.Key): Ordner ist NEUER (v$vDest) als die flache Datei (v$vFlat) - Sync UEBERSPRUNGEN" -ForegroundColor Red
                Write-Host "    Erst source\$($p.FlatFile) auf v$vDest ziehen (flache Datei ist die SSOT)." -ForegroundColor Red
            } else {
                Copy-Item $srcFile $destFile -Force
                Write-Host "  + Synced: $($p.Key)" -ForegroundColor Green
            }
        } else {
            Write-Host "  . $($p.Key) up-to-date" -ForegroundColor DarkGray
        }
    }
    Write-Host ""
}

# ═══════════════════════ 2. VERSION ═══════════════════════
function Get-InoVersion {
    param([string]$FilePath)
    if (-not (Test-Path $FilePath)) { return "?" }
    $content = Get-Content $FilePath -Raw -Encoding UTF8
    
    if ($content -match 'FW_VERSION[^"]*"([^"]+)"') { return $matches[1] }
    if ($content -match 'PANEL_VERSION[^"]*"([^"]+)"') { return $matches[1] }
    if ($content -match 'PANEL_IDENT[^"]*v(\d+\.\d+)') { return $matches[1] }
    if ($content -match 'IDENT_STRING[^"]*v(\d+\.\d+)') { return $matches[1] }
    return "?"
}

function Get-LatestHexVersion {
    param([string]$Folder)
    if (-not (Test-Path $Folder)) { return "" }
    $versions = @()
    Get-ChildItem $Folder -Filter "*.hex" | ForEach-Object {
        if ($_.Name -match 'v?(\d+\.\d+)\.hex') { $versions += $matches[1] }
    }
    if ($versions.Count -eq 0) { return "" }
    if ($versions.Count -eq 1) { return [string]$versions[0] }
    $sorted = $versions | Sort-Object { [version]$_ } -Descending
    return [string]$sorted[0]
}

# ═══════════════════════ PlatformIO support ═══════════════════════
# Version of a PlatformIO panel comes from source\<Folder>\version.txt
function Get-TxtVersion {
    param([string]$FilePath)
    if (-not (Test-Path $FilePath)) { return "?" }
    $content = (Get-Content $FilePath -Raw -Encoding UTF8).Trim()
    if ($content -match '(\d+(?:\.\d+)+)') { return $matches[1] }
    return "?"
}

# Newest .bin in the output folder (counterpart of Get-LatestHexVersion)
# Version aus dem build_flag einer platformio.ini lesen, z. B.
#   -DISIS_FW_VERSION=\"0.1.0\"
# Der Wert landet per VER-Kommando beim FCC - deshalb muss er zu version.txt
# passen, sonst zeigt die Oberflaeche eine andere Version als das Panel meldet.
function Get-PioVersionFromIni {
    param([string]$IniFile, [string]$Macro)
    if (-not (Test-Path $IniFile)) { return "" }
    $pattern = [regex]::Escape($Macro) + '\s*=\s*\\?"([0-9][0-9.]*)'
    $hit = Select-String -Path $IniFile -Pattern $pattern | Select-Object -First 1
    if ($hit) { return $hit.Matches[0].Groups[1].Value }
    return ""
}

function Get-LatestBinVersion {
    param([string]$Folder)
    if (-not (Test-Path $Folder)) { return "" }
    $versions = @()
    Get-ChildItem $Folder -Filter "*.bin" | ForEach-Object {
        if ($_.Name -match 'v?(\d+(?:\.\d+)+)\.bin') { $versions += $matches[1] }
    }
    if ($versions.Count -eq 0) { return "" }
    if ($versions.Count -eq 1) { return [string]$versions[0] }
    $sorted = $versions | Sort-Object { [version]$_ } -Descending
    return [string]$sorted[0]
}

# Locate the PlatformIO executable (venv, PATH or the default penv)
function Get-PioCommand {
    foreach ($cand in @("pio", "pio.exe", "platformio",
                        (Join-Path $env:USERPROFILE ".platformio\penv\Scripts\pio.exe"))) {
        if ($cand -and (Test-Path $cand)) { return $cand }
        $cmd = Get-Command $cand -ErrorAction SilentlyContinue
        if ($cmd) { return $cmd.Source }
    }
    return $null
}

function Compare-Versions {
    param([string]$a, [string]$b)
    if ($a -eq "?" -or $b -eq "?" -or $a -eq "" -or $b -eq "") { return 0 }
    $aParts = $a -split '\.'; $bParts = $b -split '\.'
    $aMaj = [int]$aParts[0]; $aMin = [int]$aParts[1]
    $bMaj = [int]$bParts[0]; $bMin = [int]$bParts[1]
    if ($aMaj -ne $bMaj) { return ($aMaj - $bMaj) }
    return ($aMin - $bMin)
}

function Get-AllStatus {
    $results = @()
    foreach ($p in $Panels) {
        # --- PlatformIO panels (ESP32/IP): version from version.txt, .bin output
        if ($p.Pio) {
            $pioDir  = Join-Path $SourceDir $p.InoName
            $verFile = Join-Path $pioDir "version.txt"
            $binDir  = Join-Path $FirmwareDir $p.OutDir
            $verMacro = if ($p.VerMacro) { $p.VerMacro } else { "$($p.Key)_FW_VERSION" }
            $iniVer = Get-PioVersionFromIni -IniFile (Join-Path $pioDir "platformio.ini") -Macro $verMacro
            $results += [PSCustomObject]@{
                Key = $p.Key; InoVersion = Get-TxtVersion $verFile
                HexVersion = [string](Get-LatestBinVersion $binDir)
                HexDir = $binDir; InoFile = $verFile; Fqbn = "platformio"
                Pio = $p.Pio; IniVersion = $iniVer
            }
            continue
        }
        $sketchDir = Join-Path $SourceDir $p.InoName
        $inoFile   = Join-Path $sketchDir "$($p.InoName).ino"
        if (-not (Test-Path $inoFile)) { $inoFile = Join-Path $SourceDir $p.FlatFile }
        $hexDir = Join-Path $FirmwareDir $p.OutDir
        $hv = [string](Get-LatestHexVersion $hexDir)
        
        $results += [PSCustomObject]@{
            Key = $p.Key; InoVersion = Get-InoVersion $inoFile
            HexVersion = $hv
            HexDir = $hexDir; InoFile = $inoFile; Fqbn = $p.Fqbn
        }
    }
    return $results
}

function Write-StatusTable {
    param([array]$Results)
    Write-Host ("{0,-8}  {1,-8}  {2,-8}  {3,-6}  {4}" -f "Panel", "INO Ver", "HEX Ver", "Status", "Action")
    Write-Host ("-" * 65)
    $needBuild = 0
    foreach ($r in $Results) {
        $icon = "+"; $action = ""
        if ($r.IniVersion -and $r.IniVersion -ne $r.InoVersion) { $icon = "!"; $action = "VERSION MISMATCH"; $needBuild++ }
        elseif ($r.InoVersion -eq "?") { $icon = "X"; $action = "MISSING" }
        elseif ($r.HexVersion -ne "" -and (Compare-Versions $r.HexVersion $r.InoVersion) -gt 0) {
            $icon = "^"; $action = "HEX > INO"
        }
        elseif ($r.InoVersion -ne $r.HexVersion) { $icon = ">"; $action = "BUILD"; $needBuild++ }
        else { $action = "up-to-date" }
        $hv = if ($r.HexVersion) { "v{0}" -f $r.HexVersion } else { "-" }
        $iv = "v{0}" -f $r.InoVersion
        Write-Host ("{0,-8}  {1,-8}  {2,-8}  {3,-6}  {4}" -f $r.Key, $iv, $hv, $icon, $action)
    }
    $script:RebuildActive  # (caller sets this before invoking)
    Write-Host ""
    if ($script:RebuildActive) {
        Write-Host "REBUILD: all $($Results.Count) panel(s) — overwriting HEX" -ForegroundColor Yellow
    } else {
        $color = if ($needBuild -gt 0) { "Yellow" } else { "Green" }
        Write-Host "BUILD NEEDED: $needBuild panel(s)" -ForegroundColor $color
    }
    return $needBuild
}

# ═══════════════════════ ADD NEW PANEL ═══════════════════════
function Add-NewPanel {
    Write-Host "=== New Panel Detection ===" -ForegroundColor Cyan

    # ---- PlatformIO projects (folder with platformio.ini, e.g. ESP32 panels) ----
    # Runs first and does not touch the .INO flow below.  The new entry is
    # inserted above the explicit PIO-INSERT-POINT marker, so the fragile
    # ")`r`n" search used for the .INO panels is not involved.
    $knownPioDirs = $Panels | ForEach-Object { $_.InoName }
    $newPioProjects = @()
    Get-ChildItem $SourceDir -Directory -ErrorAction SilentlyContinue | ForEach-Object {
        if ((Test-Path (Join-Path $_.FullName "platformio.ini")) -and ($_.Name -notin $knownPioDirs)) {
            $newPioProjects += $_
        }
    }

    if ($newPioProjects.Count -gt 0) {
        Write-Host "  Found PlatformIO projects:" -ForegroundColor Yellow
        foreach ($proj in $newPioProjects) {
            Write-Host "    $($proj.Name)" -ForegroundColor White
            $addPio = Read-Host "  Add '$($proj.Name)' to build system? (J/N)"
            if ($addPio -notmatch '^[JjYy]') { continue }

            $pioKey = Read-Host "    Panel key (e.g. ISIS) [$($proj.Name.ToUpper())]"
            if (-not $pioKey) { $pioKey = $proj.Name.ToUpper() }
            $pioKey = $pioKey.ToUpper()

            $pioOut = Read-Host "    Output folder name [$($proj.Name.ToLower())]"
            if (-not $pioOut) { $pioOut = $proj.Name.ToLower() }

            $pioEnv = Read-Host "    PlatformIO env [esp32s3]"
            if (-not $pioEnv) { $pioEnv = "esp32s3" }

            $pioEntry = "`$Panels += @{Key=`"$pioKey`"; InoName=`"$($proj.Name)`"; FlatFile=`"`"; OutDir=`"$pioOut`"; Fqbn=`"platformio`"; Pio=`"$pioEnv`"}"
            Write-Host "    + Adding: $pioEntry" -ForegroundColor Green

            $pioScriptPath = Join-Path $ScriptDir "fwbuild.ps1"
            $pioContent = Get-Content $pioScriptPath -Raw
            $marker = "# --- PIO-INSERT-POINT"
            $markerPos = $pioContent.IndexOf($marker)
            if ($markerPos -gt 0) {
                $pioContent = $pioContent.Insert($markerPos, "$pioEntry`r`n")
                Set-Content $pioScriptPath $pioContent -NoNewline
                Write-Host "    + Inserted into fwbuild.ps1" -ForegroundColor Green
            } else {
                Write-Host "    ! Marker not found - add this line manually to `$Panels:" -ForegroundColor Yellow
                Write-Host "      $pioEntry" -ForegroundColor White
            }

            $pioOutDir = Join-Path $FirmwareDir $pioOut
            New-Item -ItemType Directory -Path $pioOutDir -Force | Out-Null
            Write-Host "    + Output folder: $pioOutDir" -ForegroundColor Green

            $script:Panels += @{Key=$pioKey; InoName=$proj.Name; FlatFile=""; OutDir=$pioOut; Fqbn="platformio"; Pio=$pioEnv}
        }
        Write-Host ""
    }

    $knownKeys = $Panels | ForEach-Object { $_.Key }
    $knownFiles = $Panels | ForEach-Object { $_.FlatFile }
    
    $newInos = @(Get-ChildItem $SourceDir -Filter "*.ino" | Where-Object {
        $_.Name -notin $knownFiles
    })
    
    if ($newInos.Count -eq 0) {
        Write-Host "  No new .INO files found." -ForegroundColor DarkGray
        return
    }
    
    Write-Host "  Found new .INO files:" -ForegroundColor Yellow
    $newInos | ForEach-Object { Write-Host "    $($_.Name)" -ForegroundColor White }
    Write-Host ""
    
    foreach ($ino in $newInos) {
        $add = Read-Host "  Add '$($ino.Name)' to build system? (J/N)"
        if ($add -notmatch '^[JjYy]') { continue }
        
        $baseName = [System.IO.Path]::GetFileNameWithoutExtension($ino.Name)
        $key = Read-Host "    Panel key (e.g. PED, DOOR) [$baseName]"
        if (-not $key) { $key = $baseName.ToUpper() }
        $key = $key.ToUpper()
        
        $outDir = Read-Host "    Output folder name [$( $key.ToLower() )]"
        if (-not $outDir) { $outDir = $key.ToLower() }
        
        Write-Host "    Board type:"
        Write-Host "      1) Arduino Micro (ATmega32U4) - Pro Micro compatible"
        Write-Host "      2) Arduino Mega 2560"
        Write-Host "      3) Arduino Uno / Nano (ATmega328P)"
        $boardChoice = Read-Host "    Select [1]"
        if (-not $boardChoice) { $boardChoice = "1" }
        
        $fqbn = switch ($boardChoice) {
            "1" { "arduino:avr:micro" }
            "2" { "arduino:avr:mega:cpu=atmega2560" }
            "3" { "arduino:avr:uno" }
            default { "arduino:avr:micro" }
        }
        
        $newEntry = "@{Key=`"$key`"; InoName=`"$key`"; FlatFile=`"$($ino.Name)`"; OutDir=`"$outDir`"; Fqbn=`"$fqbn`"}"
        
        Write-Host "    + Adding: $newEntry" -ForegroundColor Green
        
        $scriptPath = Join-Path $ScriptDir "fwbuild.ps1"
        $scriptContent = Get-Content $scriptPath -Raw
        $insertMarker = ")`r`n"
        $insertPos = $scriptContent.IndexOf($insertMarker) + 3
        if ($insertPos -lt 3) { $insertPos = $scriptContent.IndexOf("# ═══════════════════════ 1. SYNC") - 3 }
        
        $indent = "    "
        $newLine = "$indent$newEntry,`r`n"
        $scriptContent = $scriptContent.Insert($insertPos, $newLine)
        Set-Content $scriptPath $scriptContent -NoNewline
        
        $hexDir = Join-Path $FirmwareDir $outDir
        New-Item -ItemType Directory -Path $hexDir -Force | Out-Null
        Write-Host "    + Output folder: $hexDir" -ForegroundColor Green
        
        $script:Panels += @{Key=$key; InoName=$key; FlatFile=$ino.Name; OutDir=$outDir; Fqbn=$fqbn}
    }
    
    Write-Host ""
    Write-Host "  Run .\fwbuild.ps1 to see updated panel list." -ForegroundColor Cyan
}

# ═══════════════════ OTA-Payload (Anzeige-Clients) ═══════════════════
# Das OTA-Update der Anzeige-Clients holt seine Dateien aus DIESEM Repo:
# thinclient\<pfad> plus thinclient\version.json mit SHA-256 je Datei.
# Die Quellen liegen im FDC-Baum; bisher konnte das nur publish-ota.sh auf
# dem Linux-Host. Hier auf dem PC genuegt ein Aufruf:
#   .\fwbuild.ps1 -Ota -OtaHinweis "was neu ist"          (nur bauen)
#   .\fwbuild.ps1 -Ota -OtaHinweis "..." -Git             (bauen + pushen)
#   .\fwbuild.ps1 -Ota -OtaVersion 0.12.34 -Git           (Version setzen)
# Der Hinweis landet im Manifest und wird im FDC als Update-Text angezeigt.
function Get-OtaDateiliste {
    # EINE Quelle: die DATEIEN-Liste in build-manifest.py — nicht doppelt pflegen.
    $mf = Join-Path $FdcDir "deploy\thinclient\build-manifest.py"
    if (-not (Test-Path -LiteralPath $mf)) { throw "build-manifest.py fehlt: $mf" }
    $liste = @()
    $drin = $false
    foreach ($z in (Get-Content -LiteralPath $mf -Encoding UTF8)) {
        if ($z -match '^DATEIEN\s*=\s*\[') { $drin = $true; continue }
        if ($drin -and $z -match '^\]') { break }
        if ($drin -and $z -match '^\s*\(\s*"([^"]+)"\s*,\s*"([^"]+)"\s*\)') {
            $liste += [pscustomobject]@{ Install = $matches[1]; Quelle = $matches[2] }
        }
    }
    if ($liste.Count -lt 5) { throw "DATEIEN-Liste nicht lesbar ($($liste.Count) Eintraege)" }
    return $liste
}

function Build-OtaPayload {
    param([string]$Version = "", [string]$Hinweis = "")
    if (-not (Test-Path -LiteralPath $FdcDir)) {
        Write-Host "  X FDC-Baum nicht gefunden: $FdcDir" -ForegroundColor Red; return $null
    }
    $ziel = Join-Path $FirmwareDir "thinclient"
    if (-not $Version) {
        $versionDatei = Join-Path $FdcDir "deploy\thinclient\VERSION"
        if (-not (Test-Path -LiteralPath $versionDatei)) {
            Write-Host "  X VERSION fehlt: $versionDatei" -ForegroundColor Red; return $null
        }
        $Version = (Get-Content -LiteralPath $versionDatei -TotalCount 1).Trim()
    }
    $liste = Get-OtaDateiliste
    Write-Host ""
    Write-Host "=== OTA-PAYLOAD $Version  ($($liste.Count) Dateien) ===" -ForegroundColor Cyan
    $dateien = @()
    foreach ($e in $liste) {
        $src = Join-Path $FdcDir $e.Quelle
        $dst = Join-Path $ziel $e.Install
        if (-not (Test-Path -LiteralPath $src)) {
            Write-Host "  X Quelle fehlt: $src" -ForegroundColor Red; return $null
        }
        New-Item -ItemType Directory -Path (Split-Path -Parent $dst) -Force | Out-Null
        Copy-Item -LiteralPath $src -Destination $dst -Force      # binaer: kein CRLF-Umbau
        $hash = (Get-FileHash -LiteralPath $dst -Algorithm SHA256).Hash.ToLower()
        $groesse = (Get-Item -LiteralPath $dst).Length
        $dateien += [ordered]@{ pfad = $e.Install; sha256 = $hash; bytes = $groesse }
        Write-Host ("  + {0}  ({1} B)" -f $e.Install, $groesse) -ForegroundColor DarkGray
    }
    $daten = [ordered]@{
        version = $Version
        datum   = (Get-Date -Format "yyyy-MM-dd")
        hinweis = $Hinweis
        dateien = $dateien
    }
    $json = ($daten | ConvertTo-Json -Depth 5).Replace("`r`n", "`n")
    # UTF-8 OHNE BOM — ein BOM bricht den Parser auf dem Client.
    $enc = New-Object System.Text.UTF8Encoding($false)
    $manifest = Join-Path $ziel "version.json"
    [System.IO.File]::WriteAllText($manifest, $json + "`n", $enc)
    Write-Host "  + $manifest" -ForegroundColor Green
    Write-Host "  Die Clients lesen das Manifest ueber GitLab (Spiegel von GitHub, bis 30 Min" -ForegroundColor DarkGray
    Write-Host "  Verzoegerung — sofort mit ~/.hermes/scripts/gitlab_mirror.sh)." -ForegroundColor DarkGray
    return $Version
}

function Invoke-GitCommit {
    param([string]$Meldung = "")
    Write-Host ""
    Write-Host "Firmware Repo: $FirmwareDir" -ForegroundColor Cyan
    $commit = Read-Host "Jetzt committen + pushen (GitHub, danach GitLab)? (J/N)"
    if ($commit -eq "J" -or $commit -eq "j" -or $commit -eq "Y" -or $commit -eq "y") {
        Push-Location $FirmwareDir
        try {
            if (-not $Meldung) { $Meldung = "Firmware Version Update " + (Get-Date -Format "yyyy-MM-dd HH:mm") }
            Write-Host "  git add . ..." -ForegroundColor Cyan
            git add .
            Write-Host "  git commit ..." -ForegroundColor Cyan
            git commit -m $Meldung
            # Der OTA-Publisher (publish-ota.sh) committet in DASSELBE Repo
            # (thinclient/, thinclient-dev/).  Ohne Rebase-Pull scheitert der
            # Push mit "fetch first" - genau das kam am 28.12.2026 vor.
            Write-Host "  git pull --rebase (OTA-Commits einholen) ..." -ForegroundColor Cyan
            git pull --rebase origin main
            if ($LASTEXITCODE -ne 0) {
                Write-Host "  X Rebase fehlgeschlagen - bitte von Hand aufloesen (git rebase --abort macht es rueckgaengig)" -ForegroundColor Red
                return
            }
            Write-Host "  git push (GitHub) ..." -ForegroundColor Cyan
            git push
            if ($LASTEXITCODE -ne 0) {
                Write-Host "  X GitHub-Push fehlgeschlagen" -ForegroundColor Red
                return
            }
            Write-Host "  + GitHub aktuell" -ForegroundColor Green
            # Die Anzeige-Clients lesen das Manifest ueber GitLab, nicht ueber
            # GitHub. Der Spiegel-Cron (GitHub -> GitLab, --mirror --force)
            # braucht bis 30 Minuten — deshalb sofort mitpushen. Ein direkter
            # Push auf denselben Stand stoert den Spiegel nicht.
            Write-Host "  git push gitlab (den lesen die Clients) ..." -ForegroundColor Cyan
            $glAus = git push gitlab HEAD:main 2>&1
            $glAus | ForEach-Object { Write-Host "    $_" -ForegroundColor DarkGray }
            if ($LASTEXITCODE -eq 0) {
                Write-Host "  + GitLab aktuell — die Clients sehen das Update sofort" -ForegroundColor Green
                try {
                    $probe = (Invoke-WebRequest -UseBasicParsing -TimeoutSec 20 `
                        -Uri "https://gitlab.pcq-online.com/BigMaQ/SSF-FIRMWARE/-/raw/main/thinclient/version.json").Content
                    $ver = ($probe | ConvertFrom-Json).version
                    Write-Host "  Gegenprobe: GitLab liefert Version $ver (kann ein paar Sekunden zwischengespeichert sein)" -ForegroundColor DarkGray
                } catch {
                    Write-Host "  (Gegenprobe auf GitLab nicht moeglich - unkritisch)" -ForegroundColor DarkGray
                }
            } else {
                Write-Host "  ! GitLab-Push fehlgeschlagen (Anmeldung/Token?)" -ForegroundColor Yellow
                Write-Host "    Der Spiegel-Cron zieht in <= 30 Min nach, oder auf dem Hermes-Host:" -ForegroundColor Yellow
                Write-Host "    ~/.hermes/scripts/gitlab_mirror.sh" -ForegroundColor Yellow
            }
        } finally {
            Pop-Location
        }
    } else {
        Write-Host "  . Commit skipped" -ForegroundColor DarkGray
    }
}

# No params -> show help
if (-not $Build -and -not $CheckVersion -and -not $Status -and -not $AddPanel -and -not $Rebuild -and -not $Ota) {
    Write-Host @"
SSF Firmware Build Tool
=======================

  .\fwbuild.ps1 -Build              Build aller Panels
  .\fwbuild.ps1 -Build -Git         Build + Git commit/push
  .\fwbuild.ps1 -Build -Panel ACP   Nur ACP builden
  .\fwbuild.ps1 -Rebuild             Alles rebuilden (ueberschreibt HEX)
  .\fwbuild.ps1 -Rebuild -Panel RMP Nur RMP rebuilden
  .\fwbuild.ps1 -CheckVersion        Nur Versionen anzeigen
  .\fwbuild.ps1 -Status              Pruefen ob Builds ausstehen
                                     (Exit 0 = aktuell, 1 = Build noetig)
  .\fwbuild.ps1 -AddPanel            Neue .INO im Source-Ordner suchen
                                     und zum Build-System hinzufuegen
  .\fwbuild.ps1 -Ota                  OTA-Payload der Anzeige-Clients bauen
                                     (Dateien + version.json mit SHA-256)
  .\fwbuild.ps1 -Ota -Git             OTA-Payload bauen und pushen
  .\fwbuild.ps1 -Ota -OtaHinweis "…"  Kurztext fuer das Update im FDC
  .\fwbuild.ps1 -Ota -OtaVersion 0.12.34   Version ausdruecklich setzen

Panels: $($Panels.Key -join ', ')
"@
    exit 0
}

# AddPanel mode (no sync needed, standalone)
if ($AddPanel) {
    Add-NewPanel
    exit 0
}

Sync-SketchFolders
$allStatus = Get-AllStatus

if ($Panel) {
    $allStatus = @($allStatus | Where-Object { $_.Key -eq $Panel.ToUpper() })
    if ($allStatus.Count -eq 0) { Write-Host "Unknown: $Panel" -ForegroundColor Red; exit 1 }
}

if ($Status) {
    $need = Write-StatusTable $allStatus
    if ($need -gt 0) { exit 1 } else { exit 0 }
}

if ($CheckVersion) {
    Write-StatusTable $allStatus | Out-Null
    exit 0
}

# OTA-Payload der Anzeige-Clients (Dateien nach thinclient\ + version.json)
$otaMeldung = ""
if ($Ota) {
    $otaVersion = Build-OtaPayload -Version $OtaVersion -Hinweis $OtaHinweis
    if (-not $otaVersion) { exit 1 }
    $otaMeldung = "Thin-Client OTA $otaVersion" + $(if ($OtaHinweis) { " - $OtaHinweis" } else { "" })
    if (-not $Build -and -not $Rebuild) {
        if ($Git) { Invoke-GitCommit -Meldung $otaMeldung }
        exit 0
    }
}

# BUILD (with -Build or -Rebuild flag)
if (-not $Build -and -not $Rebuild) { exit 0 }

Write-Host "=== FIRMWARE $(if ($Rebuild) {'REBUILD'} else {'BUILD'}) ===" -ForegroundColor Cyan
$script:RebuildActive = $Rebuild
$need = Write-StatusTable $allStatus
Write-Host ""

if (-not (Test-Path $ArduinoCli)) {
    Write-Host "WARN: Arduino CLI not found at $ArduinoCli" -ForegroundColor Yellow
    Write-Host "      AVR panels will be skipped, PlatformIO panels still build." -ForegroundColor Yellow
}

$built = 0; $failed = 0; $skipped = 0

foreach ($p in $allStatus) {
    if ($p.InoVersion -eq "?") { Write-Host "  - $($p.Key): SKIP" -ForegroundColor DarkGray; $skipped++; continue }
    # Rebuild: always build | Build: only if version differs
    if (-not $Rebuild -and $p.InoVersion -eq $p.HexVersion) { Write-Host "  + $($p.Key): v$($p.InoVersion) current" -ForegroundColor DarkGray; $skipped++; continue }
    
    Write-Host "  >> $($p.Key): $(if ($Rebuild) {'REBUILD'} else {''}) v$($p.InoVersion)..." -ForegroundColor Yellow

    # ---- PlatformIO panels (ESP32 / IP panels such as the ISIS) -----------
    if ($p.Pio) {
        $pioExe = Get-PioCommand
        if (-not $pioExe) {
            Write-Host "    X PlatformIO not found - install it (pip install platformio)" -ForegroundColor Red
            $failed++; continue
        }
        $pioDir = Split-Path -Parent $p.InoFile
        $verMacro = if ($p.VerMacro) { $p.VerMacro } else { "$($p.Key)_FW_VERSION" }
        $iniVer = Get-PioVersionFromIni -IniFile (Join-Path $pioDir "platformio.ini") -Macro $verMacro
        if ($iniVer -and ($iniVer -ne $p.InoVersion)) {
            Write-Host "    X Versionskonflikt: version.txt = v$($p.InoVersion), platformio.ini = v$iniVer" -ForegroundColor Red
            Write-Host "      Beide muessen gleich sein - das Panel meldet dem FCC den platformio-Wert (VER)." -ForegroundColor DarkGray
            $failed++; continue
        }
        New-Item -ItemType Directory -Path $p.HexDir -Force | Out-Null
        $savedPio = $ErrorActionPreference
        $ErrorActionPreference = "Continue"
        & $pioExe run -d $pioDir -e $p.Pio 2>&1 | ForEach-Object { Write-Host "    $_" -ForegroundColor DarkGray }
        $pioExit = $LASTEXITCODE
        $ErrorActionPreference = $savedPio
        $binSrc = Join-Path $pioDir ".pio\build\$($p.Pio)\firmware.bin"
        if ($pioExit -ne 0 -or -not (Test-Path $binSrc)) {
            Write-Host "    X PlatformIO build failed (exit $pioExit)" -ForegroundColor Red
            $failed++; continue
        }
        $destBin = Join-Path $p.HexDir "$($p.OutDir)_v$($p.InoVersion).bin"
        Copy-Item $binSrc $destBin -Force
        Write-Host "    + $destBin" -ForegroundColor Green
        $built++
        continue
    }

    # ---- AVR panels (Arduino CLI) ----------------------------------------
    if (-not (Test-Path $ArduinoCli)) {
        Write-Host "    X Arduino CLI not found" -ForegroundColor Red
        $failed++; continue
    }
    $buildDir = Join-Path $FirmwareDir "_build\$($p.Key)"
    $hexDir   = $p.HexDir
    $sketchFolder = Split-Path -Parent $p.InoFile
    
    New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
    New-Item -ItemType Directory -Path $hexDir -Force | Out-Null
    
    $savedEAP = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    $result = & $ArduinoCli compile --fqbn $p.Fqbn --build-path $buildDir $sketchFolder 2>&1
    $ErrorActionPreference = $savedEAP
    
    $hexFiles = @(Get-ChildItem $buildDir -Filter "*.hex" -ErrorAction SilentlyContinue)
    $hexFile = $null
    foreach ($hf in $hexFiles) { if ($hf.Name -notmatch "bootloader") { $hexFile = $hf; break } }
    if (-not $hexFile -and $hexFiles.Count -gt 0) { $hexFile = $hexFiles[0] }
    
    if ($LASTEXITCODE -ne 0 -and -not $hexFile) {
        Write-Host "    X COMPILE FAILED" -ForegroundColor Red
        $result | Select-Object -Last 6 | ForEach-Object { Write-Host "    $_" -ForegroundColor DarkGray }
        $failed++; continue
    }
    
    if ($LASTEXITCODE -ne 0 -and $hexFile) {
        Write-Host "    ! Compiled with warnings (low memory), using .hex" -ForegroundColor DarkYellow
    }
    
    if (-not $hexFile) { Write-Host "    X No .hex" -ForegroundColor Red; $failed++; continue }
    
    $destPath = Join-Path $hexDir "v$($p.InoVersion).hex"
    Copy-Item $hexFile.FullName $destPath -Force
    Write-Host "    + $destPath" -ForegroundColor Green
    $built++
}

Write-Host ""
Write-Host "=== SUMMARY: $built built, $failed failed, $skipped skipped ===" -ForegroundColor Cyan

# Git commit (mit -Git Flag immer anbieten, auch wenn kein Panel neu gebaut wurde)
if ($Git) {
    Write-Host ""
    if ($built -eq 0) {
        Write-Host "  (alle Panels aktuell, kein neuer Build)" -ForegroundColor DarkGray
    }
    Invoke-GitCommit -Meldung $otaMeldung
}

if ($failed -gt 0) { exit 1 } else { exit 0 }
