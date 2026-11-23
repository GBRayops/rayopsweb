# Fabrique le zip de demonstration client : la console en rejeu sur un PC
# Windows, sans camera ni materiel. La doc livree au client est
# docs/INSTALLATION_CLIENT.html (copiee en LISEZMOI.html dans le zip).
#
# Le zip contient la version d'EXECUTION : le code Python, le frontend deja
# construit (le client n'a pas besoin de Node), MediaMTX avec sa licence MIT
# (mediamtx-LICENSE.txt, versionne), la ou les sessions de test. Rien d'interne : ni tests, ni docs de l'equipe, ni sources du
# frontend.
#
# ffmpeg n'est PAS inclus : les builds Windows courantes sont sous GPL, et les
# redistribuer obligerait a fournir leurs sources. La doc le fait installer
# par winget, et start_replay.ps1 le trouve dans le PATH.
#
# Usage :
#   .\package_demo.ps1
#   .\package_demo.ps1 -Sessions fake_0_20260908_151056, ma_vraie_session
#   .\package_demo.ps1 -Out D:\livraisons\rayops-demo.zip -SkipBuild

param(
    [string[]]$Sessions = @("fake_0_20260908_151056"),
    [string]$Out        = "",
    # Reprend frontend\dist tel quel au lieu de le reconstruire.
    [switch]$SkipBuild
)

$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
if (-not $Out) {
    $Out = Join-Path (Split-Path $root -Parent) ("rayops-demo-" + (Get-Date -Format "yyyyMMdd") + ".zip")
}
$Out = [System.IO.Path]::GetFullPath($Out)

# --- 0. Ce qui doit exister avant de commencer --------------------------------
foreach ($f in @("mediamtx.exe", "mediamtx.yml", "docs\INSTALLATION_CLIENT.html")) {
    if (-not (Test-Path (Join-Path $root $f))) { throw "$f introuvable dans le depot" }
}
foreach ($s in $Sessions) {
    if (-not (Test-Path (Join-Path $root "recordings\$s\session.json"))) {
        throw "Session introuvable : recordings\$s (pas de session.json)"
    }
}
# Le guide de design imprime : trouve par son extension (son nom contient un
# tiret long, hors ASCII, que ce script garde a l'ecart).
$guide = Get-ChildItem (Join-Path $root "docs\design") -Filter "*.pdf" | Select-Object -First 1

# git parle UTF-8 : sans ceci, un nom de fichier accentue arriverait deforme.
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
if (git -C $root status --porcelain) {
    Write-Warning "Des modifications ne sont pas commitees : le zip prend les fichiers TELS QU'ILS SONT sur le disque."
}

# --- 1. Frontend construit ----------------------------------------------------
if (-not $SkipBuild) {
    Push-Location (Join-Path $root "frontend")
    try {
        npm run build
        if ($LASTEXITCODE -ne 0) { throw "npm run build a echoue" }
    } finally { Pop-Location }
}
if (-not (Test-Path (Join-Path $root "frontend\dist\index.html"))) {
    throw "frontend\dist absent : relance sans -SkipBuild"
}

# --- 2. Fichiers du depot, moins l'interne -------------------------------------
$tmp   = Join-Path $env:TEMP ("rayops-demo-" + [guid]::NewGuid().ToString("N"))
$stage = Join-Path $tmp "RAYOPS-demo"
New-Item -ItemType Directory -Force $stage | Out-Null

# Versionnes ET nouveaux non ignores : le zip contient ce qui a ete teste. Les
# sessions, mediamtx.* et frontend\dist sont ignores par git, d'ou l'etape 3.
$files = git -C $root -c core.quotepath=off ls-files --cached --others --exclude-standard
$internal = '^(tests/|docs/|frontend/|camera_utils/calibration_example/|README\.md$|\.gitignore$|package_demo\.ps1$)'
$copied = 0
foreach ($rel in $files) {
    if ($rel -match $internal) { continue }
    $src = Join-Path $root $rel
    if (-not (Test-Path -LiteralPath $src -PathType Leaf)) { continue }  # supprime du disque
    $dst = Join-Path $stage $rel
    New-Item -ItemType Directory -Force (Split-Path $dst) | Out-Null
    Copy-Item -LiteralPath $src -Destination $dst
    $copied++
}

# --- 3. Ce que git ne versionne pas --------------------------------------------
New-Item -ItemType Directory -Force (Join-Path $stage "frontend") | Out-Null
Copy-Item -Recurse (Join-Path $root "frontend\dist") (Join-Path $stage "frontend\dist")
Copy-Item (Join-Path $root "mediamtx.exe"), (Join-Path $root "mediamtx.yml") $stage
New-Item -ItemType Directory -Force (Join-Path $stage "recordings") | Out-Null
foreach ($s in $Sessions) {
    Copy-Item -Recurse (Join-Path $root "recordings\$s") (Join-Path $stage "recordings\$s")
}
# Verifiees DANS LA COPIE (les originaux ne bougent pas) : la bibliotheque ne
# rejoue qu'une session dont le verdict est inscrit dans session.json. Sans
# ceci, le client devrait cliquer Verifier avant de pouvoir Rejouer.
$py = Join-Path $root ".venv\Scripts\python.exe"
if (Test-Path $py) {
    Push-Location $root
    try {
        & $py -c "import sys; from record_replay.recording_library import RecordingLibrary; lib = RecordingLibrary(sys.argv[1]); [print('  verification', s, '->', lib.verify(s)['status']) for s in sys.argv[2:]]" (Join-Path $stage "recordings") @Sessions
        if ($LASTEXITCODE -ne 0) { throw "verification des sessions en echec" }
    } finally { Pop-Location }
    # Le rapport texte de la verification porte les chemins de CE poste : il
    # reste ici. Le verdict, lui, est dans session.json.
    Remove-Item (Join-Path $stage "recordings\verify_*.txt") -ErrorAction SilentlyContinue
} else {
    Write-Warning ".venv absent : sessions non verifiees, le client devra cliquer Verifier avant Rejouer."
}
Copy-Item (Join-Path $root "docs\INSTALLATION_CLIENT.html") (Join-Path $stage "LISEZMOI.html")
if ($guide) { Copy-Item -LiteralPath $guide.FullName (Join-Path $stage "Guide de design.pdf") }


# Double-clic : contourne la strategie d'execution des scripts, qui bloque les
# .ps1 par defaut sur un poste Windows. En cas d'echec, la fenetre reste
# ouverte pour qu'on puisse lire l'erreur.
@(
    "@echo off",
    "rem Lance la demonstration RAYOPS - voir LISEZMOI.html",
    "powershell -NoProfile -ExecutionPolicy Bypass -File ""%~dp0start_replay.ps1"" -AdminToken demo -Open",
    "if errorlevel 1 pause"
) | Set-Content -Encoding ASCII (Join-Path $stage "DEMARRER.cmd")

# --- 4. Compression -------------------------------------------------------------
# Entree par entree, avec des '/' : sous Windows PowerShell 5.1 (.NET
# Framework), ZipFile.CreateFromDirectory ecrit des '\', hors norme -- 7-Zip ou
# un Mac en feraient des noms de fichiers contenant '\'. Tout sous RAYOPS-demo/,
# pour qu'une extraction ne s'eparpille pas.
Add-Type -AssemblyName System.IO.Compression, System.IO.Compression.FileSystem
if (Test-Path $Out) { Remove-Item -Force $Out }
$archive = [System.IO.Compression.ZipFile]::Open($Out, "Create")
try {
    # Chemin LONG reel : $env:TEMP peut etre un nom court (MAXTAR~1) alors que
    # Get-ChildItem rend les noms longs -- le prefixe serait alors decale.
    $prefix = (Get-Item -LiteralPath $tmp).FullName.TrimEnd("\").Length + 1
    Get-ChildItem -Recurse -File $stage | ForEach-Object {
        $entry = $_.FullName.Substring($prefix).Replace("\", "/")
        [void][System.IO.Compression.ZipFileExtensions]::CreateEntryFromFile(
            $archive, $_.FullName, $entry, [System.IO.Compression.CompressionLevel]::Optimal)
    }
} finally { $archive.Dispose() }
Remove-Item -Recurse -Force $tmp

$sizeMb = [math]::Round((Get-Item $Out).Length / 1MB)
Write-Host ""
Write-Host "Zip pret : $Out ($sizeMb Mo)"
Write-Host "  $copied fichiers du depot + frontend\dist + MediaMTX + session(s) : $($Sessions -join ', ')"
Write-Host "  A joindre au message : ffmpeg n'est PAS inclus (voir LISEZMOI.html, etape 1)."
