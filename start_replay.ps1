# Lance la pile de rejeu complete sur un PC Windows, sans aucune camera.
# Voir REJEU_WINDOWS.md. Quatre process, chacun dans sa propre fenetre.
#
# Les ports par defaut du document (8080 serveur, 8554 RTSP) sont souvent
# accapares sur 127.0.0.1 par le transfert de ports automatique de VS Code.
# Un bind 127.0.0.1 l'emporte sur le 0.0.0.0 de MediaMTX : ffmpeg pousserait
# alors son flux vers la machine distante au lieu du MediaMTX local, sans
# aucun message d'erreur. D'ou les ports decales par defaut ci-dessous.
#
# Premier lancement sur un poste neuf (demo client, voir
# docs/INSTALLATION_CLIENT.html) : sans .venv, le script le cree et installe
# requirements.txt SANS pypylon -- le rejeu ne l'utilise jamais (teste par
# TestNoPypylonForReplay) et le SDK Basler n'a rien a faire sur un poste sans
# camera.

param(
    [string]$ReplayDir  = "",
    [int]$WebPort       = 8080,
    [int]$RtspPort      = 8555,
    [string]$FfmpegBin  = "",
    # Cle de la bibliotheque d'enregistrements (rejouer / importer / exporter
    # depuis l'interface). Vide = bibliotheque en lecture seule, comme avant.
    [string]$AdminToken = "",
    # Ouvre l'interface dans le navigateur une fois la pile lancee.
    [switch]$Open
)

$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$py   = Join-Path $root ".venv\Scripts\python.exe"

function Find-Python {
    # `py` d'abord : le lanceur officiel. Puis `python`, sauf l'alias du
    # Microsoft Store (WindowsApps), qui ouvre le Store au lieu de s'executer.
    $launcher = Get-Command py -ErrorAction SilentlyContinue
    if ($launcher) { return @{ Exe = $launcher.Source; Args = @("-3") } }
    $python = Get-Command python -ErrorAction SilentlyContinue
    if ($python -and $python.Source -notmatch "WindowsApps") { return @{ Exe = $python.Source; Args = @() } }
    return $null
}

if (-not (Test-Path $py)) {
    $base = Find-Python
    if (-not $base) {
        throw "Python introuvable. Installe-le (winget install Python.Python.3.13), puis relance."
    }
    Write-Host "Premier lancement : creation de l'environnement Python (.venv)..."
    $venvArgs = $base.Args + @("-m", "venv", (Join-Path $root ".venv"))
    & $base.Exe @venvArgs
    if ($LASTEXITCODE -ne 0) { throw "Echec de la creation du .venv" }
    $reqs = Join-Path $env:TEMP "rayops-requirements-replay.txt"
    Get-Content (Join-Path $root "requirements.txt") |
        Where-Object { $_ -notmatch "^\s*pypylon" } |
        Set-Content -Encoding ASCII $reqs
    Write-Host "Installation des paquets (une seule fois, ~1-2 min)..."
    & $py -m pip install --disable-pip-version-check -r $reqs
    if ($LASTEXITCODE -ne 0) {
        Remove-Item -Recurse -Force (Join-Path $root ".venv")
        throw "Echec de l'installation des paquets (connexion Internet ?). Relance le script."
    }
}

# Derniere session enregistree si aucune n'est donnee
if (-not $ReplayDir) {
    $last = Get-ChildItem (Join-Path $root "recordings") -Directory -ErrorAction SilentlyContinue |
            Sort-Object Name -Descending | Select-Object -First 1
    if (-not $last) { throw "Aucune session dans recordings\ - lance d'abord : $py fake_session.py" }
    $ReplayDir = $last.FullName
}
if (-not (Test-Path (Join-Path $ReplayDir "session.json"))) {
    throw "Pas de session.json dans $ReplayDir"
}

if (-not $FfmpegBin) {
    $cmd = Get-Command ffmpeg -ErrorAction SilentlyContinue
    if ($cmd) { $FfmpegBin = $cmd.Source }
}
$mtx = Join-Path $root "mediamtx.exe"

Write-Host "Session  : $ReplayDir"
Write-Host "Interface: http://localhost:$WebPort"
if ($AdminToken) { Write-Host "Cle de la bibliotheque d'enregistrements : $AdminToken" }
Write-Host ""

function Start-Term($title, $body) {
    Start-Process powershell -ArgumentList @(
        "-NoExit", "-NoProfile", "-Command",
        "`$Host.UI.RawUI.WindowTitle='$title'; Set-Location '$root'; $body"
    )
}

# 1) MediaMTX - entree RTSP, sortie WebRTC/WHEP sur 8889
if (Test-Path $mtx) {
    Start-Term "1 MediaMTX" "`$env:MTX_RTSPADDRESS=':$RtspPort'; & '$mtx' mediamtx.yml"
    Start-Sleep -Seconds 2
} else {
    Write-Warning "mediamtx.exe absent : pas d'image couleur (repli profondeur seule, REJEU_WINDOWS.md section 6)"
}

# 2) Le serveur - interface, /ws/depth, /ws/gimbal, relais WHEP
# La cle n'est posee que si elle est donnee : sans -AdminToken, le serveur herite
# de l'environnement comme avant (une cle deja definie n'est pas effacee).
$token = if ($AdminToken) { "`$env:RECORDING_ADMIN_TOKEN='$AdminToken'; " } else { "" }
Start-Term "2 server" "`$env:WEBRTC_PORT='$WebPort'; $token& '$py' server.py"
Start-Sleep -Seconds 3

# 3) La profondeur rejouee
Start-Term "3 depth" @"
`$env:WEBRTC_PORT='$WebPort'; `$env:REPLAY_DIR='$ReplayDir'
`$env:DEPTH_BACKEND='recording'; `$env:REPLAY_ACCEPT_PARAMS='1'
& '$py' depth_publisher.py
"@

# 4) La video rejouee - inutile sans MediaMTX ni ffmpeg
if ((Test-Path $mtx) -and $FfmpegBin) {
    Start-Term "4 video" @"
`$env:WEBRTC_PORT='$WebPort'; `$env:REPLAY_DIR='$ReplayDir'
`$env:WEBRTC_CAMERA_BACKEND='replay'; `$env:REPLAY_ACCEPT_PARAMS='1'
`$env:MEDIAMTX_RTSP_URL='rtsp://localhost:$RtspPort/cam'
`$env:MEDIAMTX_FFMPEG_BIN='$FfmpegBin'
`$env:MEDIAMTX_FFMPEG_LOG='.\ffmpeg.log'
& '$py' mediamtx_publisher.py
"@
} elseif (-not $FfmpegBin) {
    Write-Warning "ffmpeg introuvable : pas d'image couleur. Installe-le (winget install Gyan.FFmpeg) ou passe -FfmpegBin C:\chemin\ffmpeg.exe"
}

Write-Host "Ouvre http://localhost:$WebPort puis, dans cet ordre :"
Write-Host "  1. bouton 'Nuage de points (profondeur)' dans la barre de gauche"
Write-Host "  2. Panneaux -> ETAL. -> panneau IMAGE & MESURE, onglet FUSION : INACTIF -> GEOMETRIQUE -> COULEUR"

if ($Open) {
    # Le temps que les publishers se connectent : la page arrive alors deja vivante.
    Start-Sleep -Seconds 4
    Start-Process "http://localhost:$WebPort"
}
