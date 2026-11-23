# RAYOPS — console de ciblage HUD (PoC)

Console plein écran (React 19 + MUI) servie par un backend Python (aiohttp)
sur un Jetson Orin. Vidéo **réelle** (caméra → MediaMTX →
WHEP, transport unique) ; réglages caméra **réels** (exposition, gain, balance
des blancs — voir « Réglages caméra » plus bas) ; **profondeur réelle** (caméra ToF Basler blaze → nuage de points
métrique, voir « Profondeur / nuage de points » plus bas) ; **tourelle réelle**
(moteurs Servosila SC-25 sur bus CAN, pilotés par clic pixel → profondeur → angles,
avec étalonnage automatique tourelle ↔ caméra — voir « Tourelle et laser » plus
bas) ; **laser** piloté par un contrôleur de tir avec armement, homme mort et
verrous, branché par défaut sur un **émulateur** du SF6100 ; **suivi de cible**
(fil/objet — calculé dans le **pipeline de capture**, en amont de l'encodage,
donc indépendant du navigateur ; moteur frontend conservé en repli). Seule l'IA
de ciblage reste **simulée**. Tourelle, laser et suivi sont un **état partagé côté serveur,
diffusé à tous les onglets/appareils connectés** : ouvrir la console sur
plusieurs postes en même temps affiche la même cible/le même suivi partout.
Détails : [`ROADMAP.md`](docs/ROADMAP.md). Déploiement :
[`ORIN_NANO.md`](docs/ORIN_NANO.md) (Jetson), transport vidéo :
[`MEDIAMTX.md`](docs/MEDIAMTX.md).

Ce document est un **aide-mémoire de commandes** — démarrer/arrêter chaque
service, builder le frontend, dépanner. Toutes les commandes se lancent depuis
la **racine du dépôt**, sauf indication contraire.

## Technologies

| Couche | Technologies |
|---|---|
| Console (navigateur) | React 19, TypeScript 6, Vite 8, MUI 9 (Emotion), Three.js via `@react-three/fiber` + `drei` (nuage de points, tracés 3D), Vitest, oxlint |
| Backend | Python 3, `aiohttp` + asyncio (HTTP, WebSocket, état partagé), process séparés reliés par WebSocket (`links/`) |
| Vidéo | MediaMTX (RTSP entrant, WebRTC/WHEP sortant), ffmpeg — x264 logiciel ou encodeur matériel Jetson `nvv4l2h264enc` (GStreamer) |
| Vision | Basler `pypylon` (couleur GigE Vision + ToF blaze), OpenCV, NumPy (suivi, détection du point laser, étalonnage RGB ↔ ToF) |
| Matériel | Servosila SC-25 sur CAN (SLCAN par `pyserial`), laser SF6100 sur port série |
| Exploitation | tmux (`launch_process.sh`), `unittest`, `py-spy`, PowerShell pour la démo Windows |
| Plateformes | Jetson Orin (cible principale), Windows (rejeu/démo) |

## Organisation du dépôt

```
server.py · mediamtx_publisher.py · depth_publisher.py      lanceurs (python server.py…)
record_session.py · fake_session.py · verify_recording.py   outils en ligne de commande
cameras/        pilotes caméra : Basler (couleur), blaze (ToF), horodatage incrusté
calib/          étalonnage RGB ↔ profondeur (artefact, détection, solveur, rejeu)
record_replay/  format d'enregistrement, capture, bibliothèque, rejeu
links/          clients WebSocket des publishers vers server.py
tracking/       moteurs de suivi (fil / objet)
motor_drives/   tourelle : moteurs (SLCAN), géométrie pixel → angles, étalonnage auto
laser_drive/    laser : protocole, pilote, simulateur, contrôleur de tir
camera_utils/   outils d'étalonnage hors ligne et échantillons de référence
frontend/       console (React) — voir frontend/README.md
tests/          tests Python : python -m unittest discover tests
docs/           documentation (déploiement, étalonnage, enregistrement…) et design/
```

- Seuls les **lanceurs** et les **outils** restent à la racine : on les lance depuis
  la racine, qui est ainsi toujours dans `sys.path`. Un nouveau module va dans le
  dossier de son périphérique ou de son domaine, et s'importe par
  `from paquet import module`.
- Les `__init__.py` restent **vides** : `server.py` ne doit charger ni cv2 ni numpy, et
  le rejeu ne doit pas charger pypylon. Les imports de caméras restent donc dans les
  fonctions qui s'en servent.
- `calibration/` (artefacts d'étalonnage du montage) et `recordings/` (sessions
  enregistrées) sont des **données** propres à la machine, ignorées par git, à ne
  pas confondre avec les paquets `calib/` et `record_replay/`.

## Services (vue d'ensemble)

| Service | Rôle | Port(s) | Log |
|---|---|---|---|
| `mediamtx` | Relais vidéo (RTSP entrée, WHEP sortie) — « encoder une fois, diffuser à N » | RTSP `8554`, WebRTC/WHEP `8889` | `mediamtx_test/mediamtx.log` |
| `mediamtx_publisher.py` | Capture caméra (OpenCV/pypylon) + horodatage pixels → lance et alimente son propre `ffmpeg` (logiciel ou matériel, voir `WEBRTC_HW_ENCODER`) → publie sur MediaMTX. Héberge aussi le **suivi de cible** si `SERVER_TRACKING=1` (voir `tracking_link.py`/`tracker_server.py`) | — (pousse vers `8554`) | `mediamtx_test/ffmpeg.log` (ffmpeg) |
| `depth_publisher.py` | **Optionnel.** Détient la caméra ToF (blaze) et pousse le nuage de points métrique en binaire sur `/ws/depth`. Exclusif avec `WEBRTC_CAMERA_BACKEND=blaze` (ouverture GigE exclusive) — voir « Profondeur / nuage de points » | — (pousse vers `server.py`) | stdout du terminal |
| `server.py` | Backend aiohttp : sert le frontend, proxy WHEP, WS gimbal/profondeur et bibliothèque. En direct, les publishers gardent les caméras; pendant une capture Record, ils les libèrent temporairement au worker d'enregistrement. | `8080` (ou `WEBRTC_PORT`) | stdout du terminal / tâche en arrière-plan |
| `frontend` (Vite) | Dev only, hot-reload | `5173` | stdout du terminal |

🐍 **Environnement Python** : un venv `.venv/` à la racine du dépôt (c'est
celui qu'active `launch_process.sh`) :

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Les dépendances Python se limitent à `aiohttp`, `numpy`, `opencv-python`,
`pypylon`, `pyserial` (tourelle, laser), `matplotlib` (graphes d'étalonnage) et
`py-spy` (diagnostic), toutes disponibles en wheels. `aiortc` et `av` (PyAV) ne
sont plus des dépendances : sur Jetson, `av` devait être compilé depuis les
sources, avec toute la chaîne `libav*-dev` (voir `ORIN_NANO.md`).

### Versions de référence

Ce qui tourne sur le Jetson de référence (relevé le 2026-10-27). Les versions
Python sont épinglées dans `requirements.txt` ; celles du frontend dans
`frontend/package-lock.json` — installer avec `npm ci` (versions exactes du
lockfile) plutôt que `npm install` (qui peut les faire monter).

| Composant | Version | Installation |
|---|---|---|
| Ubuntu | 22.04.5 LTS | — |
| Jetson Linux (L4T) | R36.5.2 | `/etc/nv_tegra_release` |
| Python | 3.10.12 | système (`python3`) |
| Node.js / npm | 24.19.0 / 11.17.0 | système (`/usr/bin/node`) |
| Basler pylon | 26.07.2 | `.deb` → `/opt/pylon` |
| pylon Supplementary Package for blaze | 1.7.2 | `.deb` (pilote GenTL du ToF) |
| CodeMeter Lite | 8.20.6558.501 | `.deb` (livré avec pylon, optionnel) |
| tmux | 3.2a | `apt` (`launch_process.sh`) |
| MediaMTX | v1.19.2 | binaire fourni dans `mediamtx_test/` |
| ffmpeg | 4.4.2 (Ubuntu 22.04) | binaire fourni dans `mediamtx_test/` |

`camera_utils/ColorAndDepthFusion/capture_images.py` et `fusion.py` (exemples
Basler, hors stack) demandent en plus `harvesters` et `open3d`, non installés
dans le venv de référence.

## Démarrage rapide

### Tout d'un coup : `launch_process.sh`

```bash
./launch_process.sh            # tourelle en calcul seulement (aucun mouvement)
./launch_process.sh --motor    # idem, moteurs activés dès le départ : la tourelle BOUGE
./launch_process.sh --rebuild  # reconstruit frontend/dist/ avant (après un changement de frontend)
./launch_process.sh --detach   # démarre en arrière-plan sans s'attacher
./launch_process.sh --install-boot    # démarre la pile à chaque boot (moteur coupé), une fois
./launch_process.sh --uninstall-boot  # annule
```

Les options se combinent (`--motor --rebuild`). Sans `--rebuild`, le `dist/`
existant est servi (construit quand même s'il manque). Au boot, le service
systemd `rayops` lance `--detach` ; se connecter en SSH puis
`./launch_process.sh` pour s'attacher à la session. Les moteurs s'activent et
se coupent à chaud depuis le panneau **DEBUG** (interrupteur en tête,
confirmation avant d'activer ; couper fige la tourelle sur place) — `--motor`
ne fait que choisir l'état de départ.

Le script configure d'abord le réseau des caméras (`camera_utils/setup_camera_network.sh` :
IP statiques, jumbo frames — `sudo` seulement s'il y a quelque chose à changer, non bloquant si une caméra est
débranchée), puis le port LAN (`camera_utils/setup_lan_network.sh`), puis ouvre une session **tmux** `rayops` avec une fenêtre par
process : MediaMTX, Backend (`:8080`), RGB (Basler), Depth (blaze), Frontend
(`npm run dev`, précédé de `npm run build` avec `--rebuild`). La session survit à une coupure SSH ;
relancer le script s'y rattache.

**Réseau LAN** — un seul profil NetworkManager `lan` sur le port Ethernet, qui
fait les deux à la fois (rien ne bascule au rebranchement) :

| Branchement | Adresse de la carte | Console |
|---|---|---|
| Réseau du bureau (routeur) | donnée par DHCP | `http://rayops.local:8080` |
| Câble direct carte ↔ portable | `10.42.0.1` (toujours présente) | `http://10.42.0.1:8080` ou `http://rayops.local:8080` |

La carte ne distribue **jamais** d'adresses. En câble direct, le portable doit
avoir une IP fixe `10.42.0.2` / `255.255.255.0` — sous Windows, l'onglet
« Configuration alternative » des propriétés IPv4 : le portable reste en DHCP
au bureau et prend cette adresse seul sans routeur. SSH : `ssh <user>@10.42.0.1`.
mDNS ne traverse pas les sous-réseaux/VLAN ni le Wi-Fi invité isolé : utiliser
alors l'IP. Configuration seule, sans lancer la pile :
`camera_utils/setup_lan_network.sh` (une fois par carte, mémorisé ensuite).

- Préfixe `Ctrl+B` ou `Ctrl+A` (le terminal VS Code intercepte `Ctrl+B`).
- Préfixe puis `0`–`4` : changer de fenêtre ; `d` : se détacher ; `K` : tout arrêter (confirmation).
- Dans une fenêtre : `Ctrl+C` arrête le process, `Entrée` le relance, `Ctrl+D` ouvre un shell.

### Ce que les scripts installent dans le système

Tout le reste vit dans le dépôt ; ces éléments sont écrits hors du dépôt, avec
`sudo`, et survivent à sa suppression ou à celle de l'utilisateur.

| Élément | Créé par | Rôle | Retirer |
|---|---|---|---|
| Service systemd `/etc/systemd/system/rayops.service` (activé) | `launch_process.sh --install-boot` | Lance `launch_process.sh --detach` au boot, moteur coupé. `User=` et chemin = utilisateur et dossier qui ont lancé `--install-boot` | `./launch_process.sh --uninstall-boot` |
| Profils NetworkManager `camera-rgb`, `camera-tof` | `camera_utils/setup_camera_network.sh` | IP fixes et MTU des liens caméra (`camera_utils/camera_network.conf`) | `sudo nmcli con delete camera-rgb camera-tof` |
| Profil NetworkManager `lan` | `camera_utils/setup_lan_network.sh` | DHCP + `10.42.0.1/24` fixe sur le port LAN | `sudo nmcli con delete lan` |
| Profil `Wired connection 1` mis en `autoconnect no` ; `lan-dhcp`, `lan-direct` supprimés | `setup_lan_network.sh` | Ancienne config LAN, gardée pour retour arrière | `sudo nmcli con modify "Wired connection 1" connection.autoconnect yes` |
| `/etc/avahi/services/rayops.service` + `allow-interfaces=` dans `/etc/avahi/avahi-daemon.conf` | `setup_lan_network.sh` | Annonce mDNS `rayops.local` (console web) sur LAN/Wi-Fi seulement. Ce n'est **pas** un service systemd : c'est un fichier du démon avahi | supprimer le fichier, retirer la ligne, `sudo systemctl restart avahi-daemon` |
| Ligne `127.0.1.1 <hostname>` dans `/etc/hosts` | `setup_lan_network.sh` | Évite que chaque `sudo` attende une résolution DNS | — (à garder) |

Le service `rayops` est un `oneshot` (`RemainAfterExit=yes`) : `systemctl
status rayops` affiche `active (exited)` même si la session tmux est morte
depuis. Vérifier la pile avec `tmux ls` (en tant que l'utilisateur du service)
ou `ps -u <user>`. Journal du démarrage : `journalctl -u rayops`. Changer
d'utilisateur ou de dossier : `--uninstall-boot`, puis `--install-boot` depuis
le nouvel utilisateur et le nouveau dossier.

Au boot, il n'y a pas de terminal pour le mot de passe `sudo` : si le réseau
caméra doit être reconfiguré, le journal montre `camera network setup failed,
continuing anyway` et la pile démarre quand même.

### Process par process

```bash
# Terminal 1 — relais vidéo MediaMTX
cd mediamtx_test
./mediamtx mediamtx.yml > mediamtx.log 2>&1 &

# Terminal 2 — capture caméra + horodatage → encode (ffmpeg géré en interne) → publie sur MediaMTX
source .venv/bin/activate
export WEBRTC_PORT=8080   # le publisher joint /ws/gimbal de server.py sur ce port
WEBRTC_CAMERA_BACKEND=basler python mediamtx_publisher.py &
# Sur Jetson avec encodeur matériel (voir ORIN_NANO.md) :
#   WEBRTC_HW_ENCODER=nvv4l2 WEBRTC_CAMERA_BACKEND=basler python mediamtx_publisher.py &

# Terminal 3 — profondeur ToF (optionnel)
source .venv/bin/activate
export WEBRTC_PORT=8080
python depth_publisher.py &

# Terminal 4 — backend (sert le frontend déjà buildé, proxy WHEP, WS gimbal)
source .venv/bin/activate
WEBRTC_HOST=0.0.0.0 WEBRTC_PORT=8080 python server.py
# Ajouter TURRET_MOTOR_ENABLE=1 seulement si le contrôleur moteur est branché
# ET qu'on veut vraiment que la tourelle bouge.
```

Ouvrir `http://<ip-de-la-carte>:8080`.

⚠️ **Ordre à respecter après un changement de frontend** : reconstruire
`frontend/dist/` **avant** de relancer `server.py`. Un ancien bundle appellerait
`/offer` ou `/ws/video`, routes qui n'existent plus — l'image resterait noire
sans erreur explicite côté serveur.

## Frontend

```bash
cd frontend
npm install          # une seule fois, ou après changement de dépendances
npm run build         # génère dist/ (2 entrées : app + styleguide.html), servi par server.py
npm run lint           # oxlint
npm run dev            # hot-reload, http://localhost:5173 (proxy /time, /mediamtx, /ws/gimbal vers 8080 — voir vite.config.ts)
```

Guide de design (imprimable, à tenir à jour — voir `frontend/CLAUDE.md`) :
`http://<ip-de-la-carte>:8080/styleguide.html` (ou `:5173/styleguide.html` en dev).

Détails (proxy dev, `npm run preview`, comment tester une modification) :
[`frontend/README.md`](frontend/README.md).

## Backend (`server.py`)

```bash
source .venv/bin/activate
WEBRTC_HOST=0.0.0.0 WEBRTC_PORT=8080 python server.py
```

Variables d'environnement (toutes optionnelles) :

| Variable | Défaut | Rôle |
|---|---|---|
| `WEBRTC_HOST` | `localhost` | `0.0.0.0` pour être accessible depuis le LAN |
| `WEBRTC_PORT` | `8080` | Port d'écoute du backend (8080 partout dans ce projet : `launch_process.sh`, proxy Vite, scripts de rejeu) |
| `MEDIAMTX_HOST` | `localhost` | Hôte de l'instance MediaMTX |
| `MEDIAMTX_WEBRTC_PORT` | `8889` | Port WHEP de MediaMTX (proxifié par le backend sous `/mediamtx/...`) |
| `CAMERA_SETTINGS_FILE` | `camera_settings.json` (à côté de `server.py`) | Où sont **mémorisés sur la carte** les réglages caméra de l'opérateur, réappliqués au démarrage — voir « Réglages caméra » |
| `RECORD_DIR` | `recordings/` | Bibliothèque des captures RGB+ToF; peut viser un disque ou un partage déjà monté. |
| `RECORDING_ADMIN_TOKEN` | *(vide)* | Clé requise pour capturer, importer, modifier, rejouer ou supprimer. Vide = lecture seule. |
| `RECORDING_MAX_IMPORT_BYTES` | `30 Gio` | Taille décompressée maximale d'une archive importée. |
| `RECORDING_EXPORT_CACHE_KEEP` | `2` | Nombre d'archives d'export conservées. Chacune pèse autant que sa session : sans plafond, le cache doublerait l'empreinte disque de tout ce qui a été téléchargé une fois. |
| `RECORDING_EXPORT_CACHE_BYTES` | `40 Gio` | Plafond global du même cache. |
| `DEPTH_GIMBAL_WS_URL` | `ws://localhost:$WEBRTC_PORT/ws/gimbal` | Socket de contrôle capture/rejeu de `depth_publisher.py`. |

`RECORD_DIR` doit avoir **la même valeur** dans `server.py`,
`mediamtx_publisher.py` et `depth_publisher.py` : le serveur ne diffuse qu'un
identifiant de session (le broadcast `/ws/gimbal` part aussi vers les
navigateurs), et chaque publisher résout le chemin sous SON `RECORD_DIR`.

`server.py` n'a plus aucune variable liée à la caméra : `WEBRTC_SOURCE`,
`WEBRTC_CAMERA_*` et `WEBRTC_HW_ENCODER` ne le concernent plus (elles ne valent
que pour `mediamtx_publisher.py`, seul process à ouvrir la caméra). Les routes
`/offer`, `/ws/video`, `/cameras` et `POST /camera` ont été **supprimées** avec
les transports morts : MediaMTX/WHEP est le transport unique.

### Bibliothèque d'enregistrements

Le bouton **Enregistrements** du rail ouvre la bibliothèque servie par
`/api/recordings`. Une capture dure 15, 20 ou 30 secondes (arrêt manuel permis),
contient toujours RGB + ToF et reprend le format `rayops-recording/1` de
`record_session.py`. Les publishers libèrent leurs caméras sur commande puis
restaurent automatiquement leur backend de démarrage.

```bash
RECORDING_ADMIN_TOKEN='une-cle-longue-et-unique' python server.py
```

Le ZIP Zip64 est construit sur le serveur puis téléchargé. Une machine distante
n'est pas une destination directe : pour écrire sur un NAS ou un poste, monter
d'abord le partage sur le Jetson et faire pointer `RECORD_DIR` dessus.

**Toutes** les routes qui modifient ou qui SORTENT des données exigent le jeton,
export compris — une session complète ne doit pas pouvoir être aspirée par
quiconque atteint le port. L'export se fait en deux temps :
`POST /api/recordings/{id}/export` (authentifié) prépare l'archive et rend un
ticket à usage unique, puis `GET /api/recordings/download/{ticket}` la sert.
C'est ce détour qui permet au navigateur d'écrire le téléchargement en flux sur
le disque plutôt que de charger plusieurs gigaoctets en mémoire.

Le travail lourd — capture et vérification — tourne dans `record_worker.py`, un
**sous-process**, comme le solveur d'étalonnage. `server.py` n'importe donc
toujours ni cv2 ni numpy, et la fin du process garantit que les caméras GigE
Vision sont rendues même si pypylon plante.

Vérifier que le backend répond :
```bash
curl http://127.0.0.1:8080/time
```

## MediaMTX + capture caméra

```bash
# Démarrer MediaMTX
cd mediamtx_test
./mediamtx mediamtx.yml > mediamtx.log 2>&1 &

# Démarrer la capture caméra (voir docs/MEDIAMTX.md pour le détail)
source .venv/bin/activate
python mediamtx_publisher.py &
```

`mediamtx_publisher.py` lance et alimente lui-même son `ffmpeg` (plus besoin
de le piper séparément) — variables d'environnement (toutes optionnelles) :

| Variable | Défaut | Rôle |
|---|---|---|
| `WEBRTC_CAMERA_BACKEND` | `usb` | `usb` (webcam via OpenCV/V4L2), `basler` (caméra GigE Vision, ex. acA1300-75gc / ace 2, via `pypylon` — voir `basler_camera.py`), `blaze` (ToF), `testpattern` (**aucune caméra** : mire synthétique horodatée, tout le pipeline et toute la télémétrie fonctionnent sans matériel) ou `replay` (**aucune caméra ni SDK** : rejeu de données de capteur RÉELLES enregistrées — voir `ENREGISTREMENT.md`). |
| `WEBRTC_BASLER_SERIAL` | *(vide)* | Numéro de série de la caméra Basler à ouvrir si plusieurs sont détectées (`WEBRTC_CAMERA_BACKEND=basler` uniquement) ; vide = première trouvée. |
| `WEBRTC_BLAZE_SERIAL` | *(vide)* | Numéro de série de la caméra ToF (`WEBRTC_CAMERA_BACKEND=blaze`, et `depth_publisher.py`) ; vide = première trouvée. |
| `WEBRTC_HW_ENCODER` | *(vide)* | *(vide)* = logiciel x264 (inchangé). `nvenc`/`v4l2m2m` : NE FONCTIONNENT PAS sur Jetson (voir `ORIN_NANO.md`). `nvv4l2` (Jetson, `mediamtx_publisher.py` uniquement) : encodage matériel réel confirmé, nécessite `sudo apt install nvidia-l4t-gstreamer` — voir `ORIN_NANO.md`. Repli automatique sur logiciel si l'encodeur matériel ne démarre pas (voir `mediamtx_test/ffmpeg.log`). |
| `MEDIAMTX_FFMPEG_BIN` | `./mediamtx_test/ffmpeg` | Chemin du binaire ffmpeg |
| `MEDIAMTX_RTSP_URL` | `rtsp://localhost:8554/cam` | Cible RTSP (MediaMTX) |
| `MEDIAMTX_HW_BITRATE` | `4M` | Bitrate explicite pour les encodeurs matériels (le chemin logiciel garde son réglage CRF implicite, inchangé) |
| `MEDIAMTX_FFMPEG_LOG` | `mediamtx_test/ffmpeg.log` | Log de sortie ffmpeg (stdout+stderr) |
| `SERVER_TRACKING` | *(vide)* | `1` active le **suivi de cible dans le pipeline de capture** (frame brute, avant encodage) — voir [`SUIVI_SERVEUR.md`](docs/SUIVI_SERVEUR.md). Désactivé par défaut : le chemin vidéo est alors strictement inchangé (aucun thread, aucune socket, modules de suivi même pas importés) et le frontend retombe sur son moteur local. |
| `MEDIAMTX_TRACK_WS_URL` | `ws://localhost:${WEBRTC_PORT:-8080}/ws/gimbal` | `/ws/gimbal` de `server.py`, où le suivi publie ses résultats et lit la ROI demandée |
| `MEDIAMTX_TRACK_HZ` | `20` | Cadence du suivi. Borne aussi le nombre de copies de frame par seconde — inutile de suivre à `FPS`, le gimbal glisse à vitesse angulaire finie |
| `MEDIAMTX_TRACK_PROC_W` | `480` | Largeur de traitement du suivi (identique à `PROC_W` du moteur frontend) |
| `SERVER_CAMERA_CONTROL` | `1` (**actif**) | `0` désactive le pilotage des réglages caméra depuis le panneau. Contrairement au suivi, actif par défaut : c'est le seul chemin par lequel l'opérateur peut régler l'exposition, et il ne coûte qu'un thread à 10 Hz. Ne s'engage de toute façon que si la source est une caméra Basler. |

Caméra Basler GigE Vision (`WEBRTC_CAMERA_BACKEND=basler`) : la carte réseau
reliée à la caméra doit être sur le même sous-réseau qu'elle (les caméras
Basler retombent en adresse link-local `169.254.0.0/16` sans DHCP — voir
`ip addr add <ip>/16 dev <interface>`, ne pas oublier `dev` sous peine de
`Error: either "local" is duplicate, or "..." is a garbage.`). Résolution/fps
demandés (`WEBRTC_CAMERA_WIDTH`/`_HEIGHT`/`_FPS`) sont clampés à ce que le
modèle branché supporte réellement — un message au démarrage indique la
résolution effective si elle diffère de la demande.

Page de test WHEP intégrée à MediaMTX (sans passer par le backend) :
`http://<ip-de-la-carte>:8889/cam`.

## Profondeur / nuage de points (caméra ToF)

Le nuage de points du HUD affiche de **vraies** mesures dès que
`depth_publisher.py` tourne — sinon il retombe sur un champ simulé et
l'annonce (`SOURCE : SIMULÉ` dans le panneau « NUAGE »).

```bash
WEBRTC_BLAZE_SERIAL=25579706 python depth_publisher.py
```

Trois choses valent d'être sues avant de toucher à ce chemin :

- **Ça ne passe pas par MediaMTX, et ça ne peut pas.** MediaMTX ne transporte
  que des codecs audio/vidéo ; H.264 est 8 bits et avec perte, donc les
  millimètres n'y survivent pas. Le nuage passe par un canal binaire dédié,
  `/ws/depth` — en-tête de 56 octets + charge `uint16`, décodé par
  `frontend/src/lib/depthFrame.ts`, miroir exact de `depth_link.py`.
- **Ça ne passe pas non plus par `/ws/gimbal`.** Sa diffusion séquentielle à
  50 Hz porte la boucle de suivi : y intercaler une frame de 38 ko (ou 614 ko
  en densité « complet ») retarderait les commandes de tourelle derrière elle.
- **Le `Mono16` de la blaze n'est pas en millimètres.** Ce sont des unités à
  l'échelle `Scan3dCoordinateScale` (0,15259 mm/unité), et `Range` est déjà la
  profondeur sur l'axe optique — pas la distance radiale. Les deux points ont
  été établis sur le matériel, pas depuis la documentation ; le détail de la
  vérification est dans la docstring de `blaze_camera.py`.

`WEBRTC_CAMERA_BACKEND=blaze` (flux vidéo de la carte de profondeur colorisée)
et `depth_publisher.py` sont **mutuellement exclusifs** : les caméras GigE
Vision s'ouvrent en accès exclusif.

### Récupérer des points manquants

Le capteur ne rend rien là où la mesure échoue : hors portée (< 0,3 m ou au-delà
de la portée réglée), surface trop sombre, angle rasant, ou **saturation**. Sur
une scène d'intérieur ensoleillée, c'est couramment la moitié de l'image. Le
panneau **CAPTEUR ToF** expose les réglages qui comptent — mesurés sur scène
réelle (0,1–1,6 m, fenêtre au soleil) :

| Réglage | Effet mesuré sur les pixels valides |
|---|---|
| Exposition 1000 → 250 µs | **28 % → 40 %** — à 1000 µs (le maximum) les surfaces proches et claires saturent |
| `outlier_removal` + `ambiguity_filter` coupés | **28 % → 44 %** — au prix de points moins fiables |
| Les deux ensemble | **34 % → 67 %** |
| Mode `LongRange` → `ShortRange` | 28,1 % → 28,0 % — **aucun effet notable** |
| Seuil de confiance 320 → 0 | 28,1 % → 28,0 % — **aucun effet notable** |

Contre-intuitif mais mesuré : le mode de fonctionnement et le seuil de confiance
ne changent quasiment rien ici. Les deux vrais leviers sont l'exposition et les
filtres de post-traitement.

Les bornes et les choix affichés sont **lus sur la caméra** à chaque
changement — ils dépendent du mode courant — et une valeur hors bornes ou hors
pas d'incrément est ramenée à une valeur valide plutôt que refusée.

### Colorisation

La colormap s'ajuste au **contenu de la scène** et non à la portée matérielle :
calée sur 0–10 m, une pièce tenant entre 0,3 et 2 m n'occuperait que 15 % du
dégradé et paraîtrait d'une seule teinte. Les bornes actives sont affichées dans
le panneau (`PLAGE COULEUR`) — sans quoi une couleur ne voudrait plus rien dire.

Le nuage **est recalé** sur l'image couleur depuis le panneau `FUSION RGB↔ToF`
(bascule `INACTIF / GÉOMÉTRIQUE / COULEUR RÉELLE`). Voir `CALIBRATION.md` pour
l'étalonnage, sa qualité mesurée et ses limites — notamment le fait que
l'artefact actuel **dérive visiblement en bord de champ** (couverture radiale
55,9 %), ce que le panneau affiche explicitement.

Hors fusion, le nuage reste exprimé dans le repère du capteur ToF : son cadre
(1280×1024, soit 5:4 pour la couleur ; 640×480, soit 4:3 pour la blaze) ne
coïncide alors pas avec la vidéo, et le cadre pointillé le dit.

## Réglages caméra (panneau « CAMÉRA »)

Exposition, gain et balance des blancs sont pilotables depuis l'interface. Trois
choses à comprendre pour ne pas chercher au mauvais endroit :

**1. La caméra n'est PAS dans `server.py`.** Elle est détenue par
`mediamtx_publisher.py`, un process séparé. Les réglages passent donc par
`/ws/gimbal` — le seul canal qui traverse la frontière de process — et **pas**
par une API HTTP : en direct, `server.py` n'accède pas au matériel. La capture
Record est une bascule explicite et temporaire après libération des deux
publishers. Chaîne normale des réglages :
panneau (`useCameraLink.ts`) → `server.py` (liste blanche + mémorisation) →
`camera_link.py` (thread dédié, ~10 Hz) → `basler_camera.py` (écritures
GenICam).

Seules ~11 **clés logiques** circulent sur le fil (`exposure_time`, `gain`,
`wb_red`…), jamais de noms GenICam bruts. C'est ce qui rend *impossible* qu'un
client bogué écrive `Width` — ce qui cisaillerait le flux définitivement, ffmpeg
réinterprétant des octets bruts aux mauvaises dimensions.

**2. Deux conventions GenICam, résolues à l'exécution.** Selon le modèle, un
même réglage porte deux noms : **SFNC 1.x** (`ExposureTimeAbs`, `GainRaw`,
`AcquisitionFrameRateAbs` — GigE classique, la acA1300-75gc) ou **SFNC 2.x**
(`ExposureTime`, `Gain`, `AcquisitionFrameRate` — USB3, ace 2). pypylon expose
les deux noms sur toute caméra ; celui qui n'existe pas est un
`PlaceholderParameter` qui lève dès qu'on y touche. Le discriminant est
`IsAvailable()`, **pas** `IsWritable()` (`ExposureTime` n'est pas inscriptible
tant que `ExposureAuto == Continuous`, un état parfaitement valide).

Conséquence pratique : **les unités ne sont pas comparables** entre conventions
— `Gain` est en dB, `GainRaw` en DN entiers, avec des bornes qui diffèrent de
plusieurs ordres de grandeur. Le panneau lit l'unité et les bornes sur la caméra
et les affiche telles quelles ; il ne code rien en dur. Un capteur **monochrome**
n'a aucune balance des blancs : la section disparaît au lieu d'être grisée.

**3. Exposition ↔ cadence.** Une exposition plus longue que la période d'image
divise **en silence** la cadence réelle de la scène (et ajoute du flou de bougé,
ce qui dégrade le suivi) : tous les affichages de fps continuent d'indiquer la
cadence de *livraison*, inchangée, parce que la boucle vidéo est cadencée par la
contre-pression d'ffmpeg et non par la caméra. L'exposition est donc plafonnée à
**0,95 × la période d'image** — à trois endroits, sinon le plafond est
contournable : le `max` rapporté au curseur, l'écriture elle-même, et
`AutoExposureTimeUpperLimit` (sans ce troisième, il suffit d'activer
l'auto-exposition et d'entrer dans une pièce sombre). La case « étendre au-delà
de la cadence » lève le plafond en connaissance de cause.

**Diagnostic GVSP.** Le bloc CAPTEUR affiche la cadence **demandée / possible /
mesurée**. La mesurée est comptée sur les frames *neuves* reçues du capteur : le
fps côté navigateur ne peut pas la montrer (il compte les doublons de la boucle
vidéo, ~48/s pour une caméra à 30 fps). Quand elle tombe sous 90 % de la
possible, le panneau avertit et affiche la taille de paquet GVSP : la valeur par
défaut des caméras (souvent 8000, des jumbo frames) dépasse le MTU 1500 de la
plupart des interfaces, chaque paquet est fragmenté/perdu et le capteur plafonne
très en dessous du fps demandé — observé : **11 fps livrés pour 30 demandés**,
revenus à ~29,6 en passant à `WEBRTC_BASLER_PACKET_SIZE=1440`.

**Persistance.** Les réglages sont mémorisés dans `camera_settings.json`
(`CAMERA_SETTINGS_FILE`) et réappliqués au démarrage : un redémarrage du serveur
*ou de la carte* ne ramène pas l'exposition aux défauts. Le retour aux défauts
est une commande explicite (bouton « Réinitialiser les réglages »), pas un effet
de bord d'un redémarrage. Tuer le publisher grise les contrôles mais **conserve**
la commande, réappliquée automatiquement à son retour.

### Tester sans aucune caméra

```bash
WEBRTC_CAMERA_BACKEND=testpattern python mediamtx_publisher.py &
```

Mire synthétique générée dans le publisher, avec l'horodatage en pixels normal —
donc latence et FPS s'affichent comme avec une vraie caméra. (Le `testsrc2`
d'ffmpeg ferait la même image mais sans horodatage : télémétrie vide.) Le
panneau Caméra affiche alors « aucune caméra pilotable » : cette source n'a pas
de réglages GenICam.

#### Rejouer de VRAIES données de capteur — voir `ENREGISTREMENT.md`

La mire suffit pour la plomberie, mais elle n'a ni bruit ToF, ni mouvement, ni
pixels invalides : rien à se mettre sous la dent pour le suivi, le nuage de
points ou la fusion. Le backend `replay` rejoue un enregistrement **réel** à
travers les mêmes pipelines.

```bash
REPLAY_DIR=recordings/20260915-141207-marche-cible-1m
WEBRTC_CAMERA_BACKEND=replay REPLAY_DIR=$REPLAY_DIR python mediamtx_publisher.py &
DEPTH_BACKEND=recording     REPLAY_DIR=$REPLAY_DIR python depth_publisher.py &
```

Les deux processus se **verrouillent en phase sans se parler** (la position est
une fonction pure de l'horloge murale), donc l'ordre de démarrage n'importe pas.
Le panneau Caméra reste vivant, aux **vraies bornes GenICam enregistrées**, mais
en lecture seule et avec le modèle suffixé « (rejeu) » — au rejeu, bouger un
curseur ne peut pas changer les pixels.

Le chemin profondeur ne demande **pas** `mediamtx` : `/ws/depth` est de
l'aiohttp pur dans `server.py`. Un poste sans le binaire MediaMTX, et même sans
SDK Basler, fait donc tourner tout le travail sur le nuage de points et la
fusion — ce qui permet de développer à plusieurs, là où une caméra GigE ne sert
qu'une personne à la fois.

Enregistrer se fait avec `python record_session.py` (caméras branchées), après
un `RECORD_SELFTEST=1` qui mesure le débit sans toucher aux caméras. Format,
plan de tournage, checklist du jour J et variables : `ENREGISTREMENT.md`.

Et si aucun enregistrement n'est encore disponible, `python fake_session.py`
fabrique une session **factice mais géométriquement vraie** (le plan de la mire
d'étalonnage et sa photo couleur, écrits par le vrai enregistreur) : de quoi
remplir `REPLAY_DIR` et voir le nuage recalé, la vidéo et les panneaux caméra
sans matériel. Variables `FAKE_*` et limites dans `ENREGISTREMENT.md` §1,
comparaison des rejeux dans `CALIBRATION.md` §5.1.

### Redémarrer la capture caméra (image figée)

Symptôme : l'image ne bouge plus mais la petite bande noir/blanc en haut à
gauche (horodatage pixels) continue de clignoter, et FPS/latence semblent
« vivants ». C'est `cap.read()` (OpenCV/V4L2, dans `mediamtx_publisher.py`) qui
reste bloqué sur la dernière frame — arrive après une capture continue de
longue durée (webcam USB). Le correctif est de relancer la capture (pas
MediaMTX, ni le backend) :

```bash
# 1. Trouver les PID du pipeline caméra (python + ffmpeg, PAS mediamtx lui-même)
pgrep -af "mediamtx_publisher.py|mediamtx_test/ffmpeg"

# 2. Les arrêter
kill <pid_python> <pid_ffmpeg>

# 3. Vérifier que /dev/video0 est libéré
fuser /dev/video0   # doit ne rien afficher

# 4. Relancer (même commande que "Démarrage rapide" ci-dessus)
source .venv/bin/activate
python mediamtx_publisher.py &
```

Vérifier que l'image bouge à nouveau (deux frames RTSP quelques secondes
d'écart, doivent différer) :
```bash
./mediamtx_test/ffmpeg -y -rtsp_transport tcp -i rtsp://localhost:8554/cam -frames:v 1 /tmp/a.png -loglevel error
sleep 4
./mediamtx_test/ffmpeg -y -rtsp_transport tcp -i rtsp://localhost:8554/cam -frames:v 1 /tmp/b.png -loglevel error
md5sum /tmp/a.png /tmp/b.png   # doivent différer
```

## Tourelle et laser

**Chaîne de visée** : clic dans la vidéo → pixel → profondeur ToF au pixel →
angles pan/tilt (`frontend/src/lib/turretAngles.ts`, porté de
`motor_drives/pixel_to_turret_angles.py`) → `turret_target` sur `/ws/gimbal` →
`motor_drives/turret_send.py` → consignes « Work Zone Count » aux deux SC-25 par
SLCAN. Le driver se met hors tension s'il ne reçoit plus de consigne : une
boucle de maintien la renvoie à 5 Hz jusqu'à la cible suivante.

**Sûreté par défaut** : sans `TURRET_MOTOR_ENABLE=1`, le serveur calcule et
journalise les angles mais n'envoie **rien** au contrôleur moteur. Le laser,
lui, tourne par défaut sur l'émulateur `laser_drive/fake_sf6100.py`. Le
navigateur n'envoie que des intentions (armer, tirer, tracé) et un keepalive ;
`laser_drive/laser_control.py` coupe l'émission et pose une faute à la moindre
anomalie (onglet muet ou fermé, lien série perdu, verrou matériel, point hors
débattement). La faute bloque le tir jusqu'à acquittement de l'opérateur.

| Variable | Défaut | Rôle |
|---|---|---|
| `TURRET_MOTOR_ENABLE` | *(vide)* | `1` = envoi réel aux moteurs. La tourelle BOUGE : dégager la zone. |
| `TURRET_SERIAL_PORT` | premier `/dev/serial/by-id/usb-Servosila_Device_*-if00`, sinon `/dev/ttyACM0` | Port SLCAN du contrôleur. Le chemin by-id reste stable après un rebranchement USB. |
| `TURRET_LINE_MOVES` | `1` | Chaque clic va en ligne droite (en 3D) depuis le point précédent ; `0` = saut direct, trajet courbe. |
| `TURRET_PATH_SPEED_FRACTION` | `0.8` | Fraction de la vitesse max utilisée sur les trajets. |
| `TURRET_PAN_MAX_COUNTS_S` / `TURRET_TILT_MAX_COUNTS_S` | `400000` / `200000` | Vitesse max par axe (counts/s). |
| `TURRET_PAN_LEAD_S` / `TURRET_TILT_LEAD_S` | `1.55` / `1.0` | Avance de consigne par axe, pour que les deux axes restent synchrones sur le chemin. |
| `TURRET_LANDING_CORRECTION` | `1` | Correction d'arrivée : le variateur s'arrête dans sa dead zone, avant la cible ; la consigne envoyée est donc décalée d'une dead zone au-delà pour qu'il atterrisse dessus. `0` = désactivée. |
| `LASER_BACKEND` | `mock` | `mock` = vrai driver SF6100 sur émulateur série ; `sf6100` = laser réel sur `LASER_PORT` (115200 bauds). |
| `LASER_PORT` | *(vide)* | Port série du laser réel. |
| `LASER_CENTERED_MM` | `5` | Seuil « centré sur la cible » de la détection du point laser (panneau DEBUG). |

**Étalonnage tourelle ↔ caméra** : `motor_drives/auto_calibration.py` balaie
une grille (7 × 7 par défaut), détecte le point laser dans l'image
(`find_laser_dot.py`, centre sous-pixel), lit la profondeur ToF au pixel et
enregistre chaque échantillon dans `motor_drives/calibration_samples_auto.json`.
Prérequis : `TURRET_MOTOR_ENABLE=1`, laser allumé, vidéo et profondeur actives.

```bash
python motor_drives/auto_calibration.py                 # grille image 7 x 7
python motor_drives/auto_calibration.py --cols 8 --rows 6
python motor_drives/auto_calibration.py --plot          # carte 2D des écarts seulement
```

Le bouton **contrôler l'étalonnage** du panneau DEBUG lance le même script en
sous-process (grilles 3 × 3 à 7 × 7). Ses échantillons vont dans `logs/autocal/`
pour ne pas polluer le jeu de référence. À la fin, il propose des décalages
pan/tilt, que l'opérateur applique à chaud d'un clic
(`motor_drives/turret_angle_offsets.json`).

Outils moteur (ligne de commande) : `read_encoders.py` / `watch_encoders.py`
(encodeurs, bornes de débattement), `motion_test.py`, `drive_backup.py`
(sauvegarde des paramètres des drivers). La documentation Servosila (PDF) est
dans `motor_drives/`.

## Vérifier ce qui tourne

```bash
pgrep -af "mediamtx |mediamtx_publisher.py|depth_publisher.py|mediamtx_test/ffmpeg|python server.py"
ss -ltnp | grep -E ":8080|:8554|:8889|:5173"
```

## Arrêter proprement

Lancé par `launch_process.sh` : préfixe tmux puis `K`, ou `tmux kill-session -t rayops`.
Sinon :

```bash
pkill -f "python server.py"
pkill -f "mediamtx_publisher.py"
pkill -f "depth_publisher.py"
pkill -f "mediamtx_test/ffmpeg"
pkill -f "mediamtx_test/mediamtx"
```

## Dépannage

- **`RuntimeError: Impossible d'ouvrir la caméra`** — mauvais
  `WEBRTC_CAMERA_INDEX`, ou caméra déjà tenue par un autre process
  (`fuser /dev/video0`) : `mediamtx_publisher.py` et une commande
  `ffmpeg -f v4l2` directe sont mutuellement exclusifs sur `/dev/video0`.
  (`server.py` n'ouvre plus jamais de caméra.)
- **Image figée, horodatage qui clignote quand même** — voir « Redémarrer la
  capture caméra » ci-dessus.
- **Vidéo absente, latence/FPS vides côté navigateur** — en mode MediaMTX,
  vérifier que c'est bien `mediamtx_publisher.py` (avec horodatage) qui
  tourne, pas un `ffmpeg -f v4l2` direct (celui-ci n'incruste pas
  l'horodatage, donc latence/FPS restent vides — bitrate/jitter/pertes via
  `getStats()` continuent, eux, de s'afficher).
- **Bloqué sur `connecting`** — obfuscation mDNS des candidats ICE côté
  navigateur : voir `ORIN_NANO.md` section 7.
- **Image noire après une mise à jour du frontend** — `dist/` n'a pas été
  reconstruit : l'ancien bundle appelle `/offer`, route supprimée. `npm run
  build`, puis relancer `server.py`.
- **Panneau Caméra grisé, « aucune caméra pilotable »** — `mediamtx_publisher.py`
  n'est pas lancé, ou sa source n'est pas une caméra Basler (`usb`,
  `testpattern`), ou `SERVER_CAMERA_CONTROL=0`. Les réglages déjà envoyés sont
  conservés et réappliqués au retour du publisher.
- **Un curseur du panneau Caméra est grisé** — un mode auto tient le nœud côté
  caméra (`ExposureAuto`/`GainAuto`/`BalanceWhiteAuto` sur *Continu*) : la
  caméra refuserait l'écriture. Passer l'auto sur *Off* le libère.
- **Réglage refusé, message natif affiché** — l'écriture GenICam a échoué ; le
  message de Pylon est remonté tel quel dans le panneau et dans les logs du
  publisher.
- **`RuntimeError: Géométrie de la caméra modifiée…`** — un réglage a changé
  `Width`/`Height`/`PayloadSize` sous ffmpeg : le flux est corrompu, redémarrer
  le publisher. Ce garde existe précisément pour transformer un cisaillement
  silencieux et permanent en erreur bruyante.

## Autres documents

- [`frontend/README.md`](frontend/README.md) — commandes frontend en détail
  (dev/build/lint/preview, comment tester une modification).
- [`ORIN_NANO.md`](docs/ORIN_NANO.md) — déploiement Jetson détaillé, mDNS/ICE,
  réglages caméra.
- [`MEDIAMTX.md`](docs/MEDIAMTX.md) — transport vidéo, horodatage en pixels,
  mesures CPU multi-spectateurs.
- [`CALIBRATION.md`](docs/CALIBRATION.md) — fusion RGB ↔ profondeur : format de
  l'artefact d'étalonnage, sens et unités de l'extrinsèque, bloc `fusion` du
  protocole, mode rejeu sans caméra, et la qualité mesurée de l'étalonnage livré.
- [`ROADMAP.md`](docs/ROADMAP.md) — travail restant (frontend + backend), par épic.
- [`frontend/CLAUDE.md`](frontend/CLAUDE.md) — règles du guide de design vivant.
- **Démo client sur Windows** : `.\package_demo.ps1` fabrique le zip (console construite, MediaMTX,
  session de test, `DEMARRER.cmd`) ; la doc livrée avec est
  [`docs/INSTALLATION_CLIENT.html`](docs/INSTALLATION_CLIENT.html).
- Tous les autres documents sont dans [`docs/`](docs/). Le guide de design imprimé
  (PDF) et l'ancienne spécification SVG, remplacée par le guide vivant, sont dans
  [`docs/design/`](docs/design/).
