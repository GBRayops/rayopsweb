# Rejouer une session sur un PC Windows

Objectif : voir le nuage recalé sur l'image couleur, dans le vrai HUD, sur un PC
Windows **sans aucune caméra branchée**. La session transférée fait tout le
travail ; il ne reste qu'à installer ce que le rejeu décode et à lancer quatre
process.

Ce document décrit le cas concret d'aujourd'hui : la session
`recordings/fake_0_20260908_133103`, copiée depuis le Jetson.

---

## 1. Ce que tu as transféré

95 Mo, 6,0 s, et de quoi se vérifier lui-même :

| fichier | rôle |
|---|---|
| `session.json` | manifeste : durée, cadences, séries, sha256 de l'étalonnage |
| `rgb.mkv` + `rgb.idx` | 60 frames 1280×1024 à 10 fps, **FFV1 sans perte** |
| `depth.u16` + `depth.idx` | 120 frames 640×480 uint16 à 20 fps, brut |
| `state_rgb.json` / `state_depth.json` | les `describe()` enregistrés — ce qui fait vivre les panneaux caméra |
| `calibration_*.xml` + `capture_metadata.json` | l'étalonnage **en vigueur au moment de la capture**, avec son sha256 |
| `preview_rgb.jpg` / `preview_depth.png` | aperçus, pour vérifier d'un coup d'œil que le bon plan a été copié |

Deux conséquences pratiques :

- **`codec: "ffv1"` ⇒ ffmpeg est obligatoire côté Windows.** C'est le seul vrai
  prérequis non évident : sans lui, ni la vérification de la piste couleur ni son
  rejeu ne peuvent tourner. La profondeur, elle, est du brut lu par `memmap` et
  n'a besoin de rien.
- **Chaque frame porte son CRC32.** Un transfert tronqué ou passé en mode texte se
  détecte donc en une commande, au lieu de se manifester plus tard par un nuage
  bizarre qu'on prendrait pour un bug de code (étape 3).

---

## 2. Prérequis Windows

### Obligatoire

1. **Le dépôt à jour** — `git pull` jusqu'au commit `a6bb24b` (« Cloud point size
   fix ») au minimum. Il corrige les **deux** défauts qui rapetissaient le nuage —
   le quad synthétique de `plane_depth.py`, qui s'arrêtait à une demi-case du bord
   de la mire, et la caméra du rendu 3D écrasée côté frontend. Sur une version
   antérieure le nuage sort nettement trop petit, et on cherche un problème de
   transfert là où il n'y en a pas.

2. **Python 3 avec un venv**. `start_replay.ps1` le crée lui-même au premier lancement s'il manque
   (`requirements.txt` sans pypylon). À la main :

   ```powershell
   cd C:\chemin\vers\rayopsweb
   py -3 -m venv .venv
   .venv\Scripts\python.exe -m pip install "aiohttp>=3.9,<4" opencv-python "pyserial>=3.5"
   ```

   `pyserial` est obligatoire, même sans matériel : `server.py` importe les pilotes de la
   tourelle (`motor_drives/turret_send.py`) et du laser (`laser_drive/`).

   > ⚠️ **N'installe pas `pypylon`**, malgré `requirements.txt`. Le chemin de rejeu
   > est garanti sans pypylon — c'est même testé (`TestNoPypylonForReplay`), parce
   > que c'est exactement ce cas d'usage qui justifie tout le dispositif. Installer
   > le SDK Basler sur un poste sans caméra n'apporte rien et peut échouer.
   >
   > `opencv-python` reste nécessaire : `mediamtx_publisher.py` l'importe au niveau
   > module pour les sources USB.

3. **`ffmpeg.exe`** — build Windows, n'importe où sur le disque. Le Jetson tourne
   avec ffmpeg 4.4.2 ; toute version récente décode le FFV1.

4. **Le frontend construit** (`frontend/dist/`), que `server.py` sert directement.
   `dist/` est dans `.gitignore`, donc il **n'arrive pas par git**. Deux options :

   ```powershell
   # a) le plus léger : copier frontend\dist depuis le Jetson (4 Mo), rien à installer
   # b) le reconstruire, si Node est déjà là :
   cd frontend; npm install; npm run build; cd ..
   ```

### Nécessaire seulement pour l'image couleur

5. **`mediamtx.exe`** — release Windows de MediaMTX (le Jetson est en v1.19.2), avec
   le `mediamtx.yml` du dépôt. Il écoute RTSP `:8554` en entrée et WebRTC `:8889`
   en sortie.

Sans (4) rien ne s'affiche ; sans (3) et (5) tu gardes quand même le nuage de
points (voir §6), mais **pas** l'image sur laquelle juger le recalage — donc pas
le test qui t'intéresse.

---

## 3. D'abord : vérifier le transfert

À faire **avant** de lancer quoi que ce soit. C'est trente secondes, et ça répond
à la seule question qu'on ne veut pas se poser plus tard : « est-ce le rejeu qui
déraille, ou la copie qui est abîmée ? »

```powershell
$env:MEDIAMTX_FFMPEG_BIN="C:\chemin\vers\ffmpeg.exe"
$env:REPLAY_DIR="C:\chemin\vers\fake_0_20260908_133103"
.venv\Scripts\python.exe verify_recording.py $env:REPLAY_DIR
```

Attendu — c'est ce que donne cette session sur le Jetson :

```
depth : 120/120 frames CRC-conformes
rgb   : 60/60 frames bit-identiques à l'original (sans perte PROUVÉ)
depth : pixels valides 17.4 % en moyenne
numéro de série blaze 25579706 concordant avec l'étalonnage
      → le rejeu annoncera fusion.status="ok"
--- OK : 0 erreur(s), 0 avertissement(s) ---
```

Toute erreur ici est un problème de **copie**, pas de code : recopier en binaire
(un `.u16` ou un `.idx` passé en mode texte est irrécupérable).

> Les 17,4 % de pixels valides sont la signature du correctif de taille : une
> session générée avant lui en annonce 12,8 %. Si tu lis 12,8 %, la session
> précède le correctif — régénères-en une, ou attends-toi au nuage trop petit.

---

## 4. Lancer la pile : quatre terminaux

Raccourci : `.\start_replay.ps1` ouvre les quatre fenêtres ci-dessous, sur les ports 8080 et 8555. Ses options
sont `-ReplayDir`, `-WebPort`, `-RtspPort` et `-FfmpegBin`. Deux autres servent surtout la démo client :
`-AdminToken demo` déverrouille la bibliothèque d'enregistrements (rejouer, importer, exporter), et `-Open`
ouvre le navigateur. La démo client elle-même se fabrique avec `.\package_demo.ps1` ; sa doc est
[`INSTALLATION_CLIENT.html`](INSTALLATION_CLIENT.html).

Toutes les variables sont posées par terminal — PowerShell ne les partage pas
entre fenêtres.

### Terminal 1 — MediaMTX

```powershell
cd C:\chemin\vers\rayopsweb
.\mediamtx.exe mediamtx.yml
```

### Terminal 2 — le serveur (interface + relais WHEP)

```powershell
cd C:\chemin\vers\rayopsweb
.venv\Scripts\python.exe server.py
```

Au démarrage, il doit journaliser :

```
étalonnage fusion : ok [sample] blaze=25579706 couleur=22474043 1280x1024
  rms=1.168/2.585 couverture=55.883%
  avertissements=high_rms,low_coverage,sample_calibration
```

Cette ligne est importante : elle dit que le serveur
a trouvé le **même** étalonnage que celui avec lequel la session a été
enregistrée — l'échantillon versionné du dépôt, dont le sha256 est justement
inscrit dans `session.json`. Rien à copier de plus.

### Terminal 3 — la profondeur rejouée

```powershell
cd C:\chemin\vers\rayopsweb
$env:REPLAY_DIR="C:\chemin\vers\fake_0_20260908_133103"
$env:DEPTH_BACKEND="recording"
$env:REPLAY_ACCEPT_PARAMS="1"
.venv\Scripts\python.exe depth_publisher.py
```

### Terminal 4 — la vidéo rejouée

```powershell
cd C:\chemin\vers\rayopsweb
$env:REPLAY_DIR="C:\chemin\vers\fake_0_20260908_133103"
$env:WEBRTC_CAMERA_BACKEND="replay"
$env:REPLAY_ACCEPT_PARAMS="1"
$env:MEDIAMTX_FFMPEG_BIN="C:\chemin\vers\ffmpeg.exe"
$env:MEDIAMTX_FFMPEG_LOG=".\ffmpeg.log"
.venv\Scripts\python.exe mediamtx_publisher.py
```

> `MEDIAMTX_FFMPEG_LOG` n'est pas décoratif. Son défaut est
> `mediamtx_test/ffmpeg.log`, un chemin propre au déploiement Jetson : sur un
> dépôt fraîchement cloné le dossier n'existe pas, et le publisher meurt sur
> `FileNotFoundError` **après** avoir annoncé qu'il avait ouvert le rejeu — ce qui
> donne un message trompeur. Pointe-le sur un dossier qui existe.

`REPLAY_ACCEPT_PARAMS=1` fait que le panneau caméra **accepte** les écritures et
les répète, sans toucher aux pixels. C'est ce qui rend la maquette utile pour
travailler l'UI ; sans lui les curseurs sont en lecture seule.

Les deux publishers se **verrouillent en phase sans se parler** : la position dans
le clip est une fonction pure de l'horloge murale. L'ordre et le moment de leur
démarrage n'ont donc aucune importance, et un redémarrage ne décale rien.

---

## 5. Ce qu'il faut voir

Navigateur sur **`http://localhost:8080`**, puis, dans cet ordre :

1. **Allumer le nuage de points** — le bouton « Nuage de points (profondeur) » dans
   la barre d'outils de gauche. Tant que personne n'est abonné, **rien n'est
   émis** : c'est voulu, mais un écran vide ressemble beaucoup à une panne.
2. Bouton « Panneaux » de la barre de gauche → préréglage **`ÉTAL.`** ; dans le panneau
   **`IMAGE & MESURE`**, onglet **`FUSION`**, passer de `INACTIF` à **`GÉOMÉTRIQUE`**,
   puis à **`COULEUR`**.

Critère d'acceptation : le rectangle de points se pose **sur la mire
photographiée**, ses bords coïncidant avec les bords de la mire imprimée. En
`COULEUR`, les points prennent la couleur de l'image sous eux. Le panneau doit
afficher `ok`.

Les avertissements `high_rms`, `low_coverage` et `sample_calibration` sont
**attendus** : ils décrivent la qualité de l'étalonnage échantillon (RMS stéréo
2,59 px, couverture radiale 55,9 %), pas un problème de rejeu. C'est aussi
pourquoi un résidu de décalage subsiste, surtout en bord de champ.

Un bandeau « FACTICE seq=… » défile en bas de l'image : c'est le seul contenu qui
bouge, la scène étant volontairement immobile. Le clip fait 6 s et boucle.

---

## 6. Sans ffmpeg ni MediaMTX : le repli profondeur seule

Les terminaux 1 et 4 sautent. `/ws/depth` est de l'aiohttp pur dans `server.py`,
donc le nuage 3D, le panneau ToF, la sélection de point et la télémétrie
fonctionnent. Ce que tu perds : l'image couleur, donc **le recalage n'est pas
jugeable** — et le bloc `stream` du panneau fusion reste vide, puisque la
géométrie couleur est rapportée par le publisher vidéo.

Utile pour travailler le nuage ou les panneaux ; inutile pour valider la fusion.

---

## 7. Pannes courantes

| symptôme | cause | correctif |
|---|---|---|
| Page blanche ou 404 sur `/` | `frontend/dist/` absent (ignoré par git) | copier `dist/` du Jetson, ou `npm run build` |
| `FileNotFoundError: 'ffmpeg'` | nom nu introuvable dans le `PATH` | `MEDIAMTX_FFMPEG_BIN` avec le chemin complet |
| `FileNotFoundError: mediamtx_test\ffmpeg.log` | dossier de log inexistant | `MEDIAMTX_FFMPEG_LOG=".\ffmpeg.log"` |
| `REPLAY_DIR n'est pas défini` | variable posée dans un autre terminal | la reposer dans celui-ci |
| Écran noir, aucun point | abonnement au nuage éteint | le bouton de la barre de gauche |
| `fusion.status: "mismatch"` | étalonnage du dépôt différent de celui de la capture | `git pull`, ou `FUSION_CALIB_FILE` sur la copie dans la session |
| Page injoignable depuis un autre poste | `server.py` n'écoute que `localhost` | `$env:WEBRTC_HOST="0.0.0.0"` |
| Nuage visiblement trop petit | dépôt antérieur à `a6bb24b`, ou session d'avant le correctif | `git pull` ; vérifier 17,4 % à l'étape 3 |

---

## 8. Au fait : tu n'es pas obligé de transférer

`fake_session.py` tourne sur Windows aussi — il ne demande que cv2, numpy et les
fixtures versionnées du dépôt :

```powershell
$env:MEDIAMTX_FFMPEG_BIN="C:\chemin\vers\ffmpeg.exe"
.venv\Scripts\python.exe fake_session.py
```

Il écrit une session neuve dans `recordings\`, la vérifie, et imprime les
commandes de rejeu déjà remplies.

Transférer garde toutefois un intérêt propre : c'est le seul moyen d'exercer le
**format sur disque et son transport** — index, CRC, décodage FFV1 sur une autre
machine et une autre architecture. Autrement dit, ça teste la chaîne par laquelle
passeront les **vrais** enregistrements le jour où les caméras seront branchées.
Régénérer teste le générateur ; transférer teste le convoyage.

---

## Voir aussi

- `ENREGISTREMENT.md` — format sur disque, phase, journée de capture, variables
  `FAKE_*` et `REPLAY_*`
- `CALIBRATION.md` §5.1 — ce que chaque rejeu prouve, et ce qu'aucun ne prouve
- `START.md` (hors dépôt, sur le Jetson) — la même pile, côté carte
