# Déploiement sur Jetson Orin NX Super — carrier board Yahboom (JetPack / Ubuntu)

Ce document couvre le déploiement de l'app telle qu'elle existe aujourd'hui
(serveur Python/aiohttp + frontend React/MUI, capture caméra dans un process
publisher séparé — USB/V4L2, Basler GigE Vision ou mire synthétique — réglages
caméra réels, curseur/manette via la Gamepad API) sur un module **Jetson
Orin NX Super**, monté sur un carrier board tiers
[Yahboom (« Orin-NX-SUPER »)](https://www.yahboom.net/study/Orin-NX-SUPER).
Transport vidéo : voir [`MEDIAMTX.md`](MEDIAMTX.md).

⚠️ Ce carrier board Yahboom accueille aussi bien l'Orin Nano que l'Orin NX/AGX
Orin — **vérifier quel module est réellement monté** avant de suivre la
section encodage ci-dessous, la différence matérielle est significative (voir
plus bas).

Suppose une webcam USB **ou** une caméra Basler GigE Vision branchée sur le
Jetson (`WEBRTC_CAMERA_BACKEND=basler`, voir la section 10 « Réglages caméra »).
Sans matériel du tout : `WEBRTC_CAMERA_BACKEND=testpattern` fait tourner le
pipeline complet, télémétrie comprise.

📦 **Installation nettement allégée depuis la suppression des transports morts.**
`aiortc` et `av` (PyAV) ne sont plus des dépendances : `requirements.txt` est
passé de 5 à 3 lignes (`aiohttp`, `opencv-python`, `pypylon`), tous disponibles
en wheels. C'est la compilation d'`av` depuis les sources qui était **le point
dur de l'installation sur cette carte** — avec toute la chaîne `libav*-dev` à
installer d'abord et de longues minutes de build. Ce n'est plus le cas. Les
sections 2 et 4 ci-dessous en tiennent compte.

**Encodeur vidéo matériel (NVENC) : disponible sur ce module, exploitable en
option, mais non vérifié sur le matériel réel.** Contrairement à l'Orin Nano
(pas de NVENC), le **Orin NX** embarque un encodeur vidéo matériel H.264/H.265.
Par défaut l'app encode toujours en **logiciel** (x264 via le binaire ffmpeg du
publisher) — mais un encodeur matériel est
**disponible en option**, activé par la variable d'environnement
**`WEBRTC_HW_ENCODER`** :

| Valeur | Effet |
|---|---|
| *(vide, défaut)* | Logiciel (x264) — comportement inchangé, celui déjà documenté ci-dessous. |
| `nvenc` | Tente `h264_nvenc` (nom de codec ffmpeg pour NVENC). |
| `v4l2m2m` | Tente `h264_v4l2m2m` (interface V4L2 M2M générique du noyau Linux — le bloc d'encodage matériel du Tegra est exposé par ce biais). |

```bash
WEBRTC_HW_ENCODER=nvenc python mediamtx_publisher.py     # seul pipeline vidéo
```

**Testé sur un Orin NX réel (JetPack R36, « Engineering Reference Developer
Kit », ffmpeg 4.4.2 extrait du paquet Ubuntu `apt-get download ffmpeg`, PAS
compilé depuis les sources)** — résultat : **ni `nvenc` ni `v4l2m2m` ne
fonctionnent sur cette unité précise**, repli automatique sur logiciel
confirmé sain dans les deux cas (aucun crash, aucune interruption du flux) :

- **`nvenc`** : échoue systématiquement avec `Cannot load libnvidia-encode.so.1`.
  Cause structurelle, pas un problème de configuration : `libnvidia-encode.so`
  est la bibliothèque du pilote NVIDIA **desktop/serveur** (GeForce/Quadro/
  Tesla) — JetPack ne l'installe jamais, le SoC Tegra intégré expose son
  encodeur matériel par un tout autre chemin. **`nvenc` ne fonctionnera donc
  jamais sur un Jetson**, quel que soit le modèle — à ne plus tenter.
- **`v4l2m2m`** : échoue avec `Could not find a valid device`. ffmpeg scanne
  les nœuds `/dev/videoN` à la recherche d'un encodeur M2M ; sur ce JetPack
  (R36), le bloc d'encodage matériel du Tegra est exposé sous
  **`/dev/v4l2-nvenc`** (nom non standard, jamais scanné par ffmpeg). Pire :
  sur cette unité précise, `/dev/v4l2-nvenc` a pour numéro de périphérique
  `1:3` — **identique à `/dev/null`** — et `v4l2-ctl -d /dev/v4l2-nvenc
  --info` échoue avec `Unable to detect what device`. Ce n'est donc pas
  qu'ffmpeg cherche au mauvais endroit : le nœud lui-même n'est qu'un
  placeholder, pas un vrai pilote V4L2, sur ce « Engineering Reference
  Developer Kit ». Cause exacte non investiguée (module noyau non chargé ?
  device-tree de ce kit ingénieur ? bloc d'encodage désactivé sur cette
  unité ?) — hors périmètre du portage logiciel, relève d'une investigation
  noyau/device-tree séparée.
- La voie matérielle réellement fonctionnelle sur Jetson passe par l'API
  propriétaire NVIDIA multimédia — **et elle est maintenant en place et
  vérifiée** (voir `WEBRTC_HW_ENCODER=nvv4l2` ci-dessous) : ni `nvenc` ni
  `v4l2m2m` ne sont la bonne voie sur Jetson, quel que soit le module.

**`WEBRTC_HW_ENCODER=nvv4l2` (MediaMTX uniquement, `mediamtx_publisher.py`) —
testé et fonctionnel sur ce même Orin NX**, en combinaison avec la caméra
Basler acA1300-75gc (`WEBRTC_CAMERA_BACKEND=basler`) :

- Nécessite le paquet système **`nvidia-l4t-gstreamer`** (fournit le plugin
  GStreamer propriétaire `nvv4l2h264enc`, qui parle correctement à l'API
  NVMEDIA/Argus du Tegra — contrairement à `h264_nvenc`/`h264_v4l2m2m`
  d'ffmpeg) : `sudo apt install -y nvidia-l4t-gstreamer`. Pas installé par
  défaut sur ce JetPack.
- Architecture : `mediamtx_publisher.py` écrit les frames BGR24 brutes dans
  un pipeline `gst-launch-1.0` (`rawvideoparse` → `videoconvert` →
  `nvvidconv` → `nvv4l2h264enc`, le vrai bloc NVENC) ; ni `h264parse` ni
  `rtspclientsink` ne sont disponibles sur ce système (`gst-plugins-bad`
  absent), donc GStreamer ne fait QUE l'encodage — un second process ffmpeg
  en aval remuxe vers RTSP sans ré-encoder (`-c copy`). Voir
  `basler_camera.py`/`mediamtx_publisher.py::_launch_gst_hw_pipeline`.
- **Confirmé matériel, pas logiciel déguisé** : benchmark isolé
  (`videotestsrc` 1280×720@30fps) → 90 frames encodées en 0,87s (~103x temps
  réel), contre ~1,6-1,7x temps réel en logiciel (x264) sur ce même Jetson
  avec la même caméra. Log de confirmation :
  `===== NvVideo: NVENC =====` / `NvMMLiteBlockCreate` (visible dans
  `mediamtx_test/ffmpeg.log`, sortie stderr de `gst-launch-1.0`).
- **Nuance importante** : la charge CPU totale du pipeline ne chute pas
  spectaculairement (observé ~65-80 % sur 4 cœurs pendant l'encodage matériel
  actif, via `tegrastats`) — l'encodage H.264 lui-même est bien déchargé sur
  le silicium NVENC, mais la capture caméra (Python/pypylon), l'incrustation
  d'horodatage (OpenCV) et surtout la conversion logicielle BGR→BGRx avant
  `nvvidconv` (`videoconvert`, requise car `nvvidconv` n'accepte pas `BGR`
  brut en entrée système — seulement `BGRx`/`RGBA`/formats YUV) restent sur
  CPU. Le gain est réel côté encodage, pas forcément visible sur la charge
  CPU globale avec cette architecture (deux process externes, plusieurs
  copies de frames via pipes).
- Repli automatique sur logiciel testé et fonctionnel si `gst-launch-1.0`
  ou le plugin sont absents/échouent (même mécanisme de `_prime_and_check`
  que pour `nvenc`/`v4l2m2m`).

Sans encodage matériel confirmé, attendez-vous à des contraintes
(résolution/fps modestes, risque de plantage sous charge
excessive si on pousse trop — voir plus bas) : le CPU 8 cœurs Cortex-A78AE de
l'Orin NX (contre 6 cœurs sur l'Orin Nano) donne
de la marge côté encodage logiciel, mais ça reste de l'encodage
logiciel tant que le matériel n'est pas confirmé actif.

> **Corollaire pour l'enregistrement des capteurs.** Ce constat s'applique
> intégralement à `record_session.py` : FFV1 (sans perte, pour le RGB) n'a
> aucun chemin matériel sur Tegra — `nvv4l2h264enc` encode du H.264, ce qui est
> sans rapport. Enregistrer 1280×1024 @ 30 fps est donc une charge **CPU** de
> ~118 Mo/s à ingérer sur ces 8 cœurs, en plus de l'écriture disque. C'est le
> risque n°1 d'une journée de capture, il se mesure **sans aucune caméra**, et
> la procédure est dans [`AUTOTEST_JETSON.md`](AUTOTEST_JETSON.md) — à lancer
> dès que le dépôt est déployé, pas la veille de la capture.

## Prérequis côté Jetson

- JetPack flashé sur le module (Ubuntu, base aarch64) et le Jetson accessible
  en SSH. **Spécifique à ce carrier board Yahboom** : le flashage lui-même
  (image fournie par Yahboom, restauration, mise à niveau "SUPER", écriture
  sur SSD NVMe plutôt que carte SD) suit leur propre procédure — se référer à
  leur documentation produit, non reproduite ici (matériel/outils tiers, pas
  vérifié dans ce dépôt). Tout ce qui suit suppose seulement que JetPack
  tourne et que le Jetson répond en SSH, peu importe la méthode de flashage.
- Si le carrier board offre un emplacement **SSD M.2 NVMe** (cas de ce board
  Yahboom, qui permet d'écrire le système directement dessus) : préférer le
  SSD à la carte SD pour la suite — `pip install` peut encore devoir compiler
  `opencv-python` depuis les sources (voir plus bas), et `npm install`/`npm run
  build` sont aussi sensibles à la vitesse de stockage.
  Nettement plus rapide et plus fiable qu'une carte SD sur la durée.
- Fichiers du dossier `rayopsweb/` déjà copiés sur le Jetson
  (`scp`/`rsync`/`git clone`).

## 1. Réglages de performance Jetson

Avant toute chose : passer en mode de performance maximal et verrouiller les
horloges. Pertinent ici car l'encodage logiciel est justement la charge
CPU/GPU la plus lourde de cette app (voir la limitation ci-dessus) :

```bash
sudo nvpmodel -m 0       # mode de puissance maximal
sudo jetson_clocks       # verrouille les horloges CPU/GPU/EMC au maximum
```

## 2. Dépendances système

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip pkg-config v4l-utils git
```

**Les paquets `libav*-dev` ne sont plus nécessaires.** Ils étaient là pour un
seul motif : permettre à `pip` de compiler `av` (PyAV) depuis les sources, faute
de wheel pour cette combinaison JetPack/Python. `av` n'est plus une dépendance
(voir la note en tête de document), donc cette étape — la plus longue et la plus
fragile de l'installation — disparaît. `pypylon` fournit un wheel
`manylinux_2_31_aarch64` qui s'installe directement (vérifié sur ce Jetson,
JetPack R36).

`pip` utilise PyPI directement, et
`opencv-python` peut encore devoir compiler la première fois (long, mais sans
intervention nécessaire).

Node.js n'est pas installé par défaut sur JetPack — installer via
NodeSource ( Node 24 LTS ; voir [`README.md`](../README.md#frontend) pour le
détail et le choix de version) :

```bash
curl -fsSL https://deb.nodesource.com/setup_24.x | sudo -E bash -
sudo apt-get install -y nodejs
node -v   # attendu : v24.x
npm -v
```

## 3. Vérifier la webcam

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/videoN --list-formats-ext   # remplacer N par l'index trouvé
```

Notez l'index (`/dev/video0`, `/dev/video1`, ...) et les résolutions/fps
supportés — la caméra active se configure au lancement du publisher (variables
d'environnement ci-dessous). Il n'y a plus de sélecteur de caméra dans
l'interface : il n'énumérait que les nœuds `/dev/videoN`, ce qu'une caméra GigE
Vision n'a pas. Le panneau Caméra expose à la place les **vrais réglages** du
capteur (section 10).

## 4. Environnement Python

```bash
cd ~/rayopsweb
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

`mediamtx_publisher.py` sélectionne déjà le bon backend OpenCV selon la
plateforme (V4L2 sous Linux) — aucune modification de code nécessaire.

## 5. Build du frontend

```bash
cd ~/rayopsweb/frontend
npm install
npm run build
```

Génère `frontend/dist/`, servi directement par `server.py`. À refaire après
toute modification de `frontend/src/`.

## 6. Lancer le serveur, accessible depuis le LAN

```bash
cd ~/rayopsweb
source .venv/bin/activate
export WEBRTC_HOST=0.0.0.0
python server.py
```

⚠️ **Reconstruire `frontend/dist/` AVANT de relancer `server.py`** après toute
modification du frontend : un ancien bundle appelle `/offer` ou `/ws/video`,
routes supprimées — l'image reste noire sans erreur explicite côté serveur.

Le serveur ne suffit pas à avoir une image : c'est `mediamtx_publisher.py` (+
`mediamtx`) qui capture et publie. Voir la section 8.

Variables d'environnement du **serveur** (toutes optionnelles) :

| Variable | Défaut | Rôle |
|---|---|---|
| `WEBRTC_HOST` | `localhost` | `0.0.0.0` pour être joignable depuis le LAN |
| `WEBRTC_PORT` | `8080` | Port d'écoute |
| `MEDIAMTX_HOST` / `MEDIAMTX_WEBRTC_PORT` | `localhost` / `8889` | Instance MediaMTX proxifiée sous `/mediamtx/...` |
| `CAMERA_SETTINGS_FILE` | `camera_settings.json` | Réglages caméra mémorisés sur la carte, réappliqués au démarrage (section 10) |

`server.py` n'a plus AUCUNE variable caméra ni encodeur : il ne touche plus au
matériel. `WEBRTC_SOURCE`, `WEBRTC_CAMERA_*` et `WEBRTC_HW_ENCODER` ne valent
que pour le publisher.

Variables du **publisher** (`mediamtx_publisher.py`) :

| Variable | Défaut | Rôle |
|---|---|---|
| `WEBRTC_CAMERA_BACKEND` | `usb` | `usb` (V4L2), `basler` (GigE Vision), `blaze` (ToF), `testpattern` (aucune caméra) |
| `WEBRTC_BASLER_SERIAL` | *(vide)* | Numéro de série si plusieurs caméras Basler ; vide = la première trouvée |
| `WEBRTC_BASLER_PACKET_SIZE` | `1440` | Taille de paquet GVSP — **ne pas augmenter** sans jumbo frames de bout en bout (section 10) |
| `WEBRTC_CAMERA_INDEX` | `0` | Index `/dev/videoN` (backend `usb`) |
| `WEBRTC_CAMERA_WIDTH` / `WEBRTC_CAMERA_HEIGHT` | `1920` / `1080` | Résolution demandée à la caméra |
| `WEBRTC_CAMERA_FPS` | `30` | FPS demandé — **ne pas monter à 60 sans tester** : 60fps en 1080p en encodage logiciel risque de saturer le CPU — ne pas supposer que c'est sûr sans l'avoir mesuré. |
| `WEBRTC_HW_ENCODER` | *(vide)* | *(vide)* = logiciel x264, `nvenc`/`v4l2m2m` (ne fonctionnent pas ici) ou `nvv4l2` — voir la section encodeur matériel ci-dessus. |
| `SERVER_CAMERA_CONTROL` | `1` (**actif**) | `0` désactive le pilotage des réglages caméra depuis le panneau (section 10). Ne s'engage que si la source est une caméra Basler. |
| `SERVER_TRACKING` | *(vide)* | `1` = suivi de cible dans le pipeline de capture. Par défaut désactivé : chemin vidéo strictement inchangé. Voir [`SUIVI_SERVEUR.md`](SUIVI_SERVEUR.md) et la section 9. |
| `MEDIAMTX_TRACK_HZ` | `20` | Cadence du suivi serveur — borne aussi le nombre de copies de frame/s. |

Récupérez l'IP du Jetson sur le LAN : `hostname -I`.

## 7. Ouvrir la page depuis un autre appareil du LAN

```
http://<ip-du-jetson>:8080
```

### ⚠️ Point de vigilance : obfuscation mDNS des candidats ICE

Dès que l'origine n'est plus `localhost`, Chrome masque par défaut les
candidats ICE de la machine cliente derrière des noms `xxxxxxxx.local`
(confidentialité réseau), ce qui peut empêcher l'établissement de la connexion
ICE — la page reste bloquée sur `connecting`. Pour un usage local et
hors-ligne, désactiver cette obfuscation côté navigateur client :

1. Ouvrir `chrome://flags/#enable-webrtc-hide-local-ips-with-mdns`
2. Mettre sur **Disabled**
3. Relancer le navigateur

Même chose pour la page de test WHEP de MediaMTX (`:8889/cam`). Ce projet a aussi
révélé un bug Chrome spécifique aux manettes Xbox en Bluetooth (Gamepad API
qui ne détecte pas la manette) résolu par une mise à jour du navigateur —
Edge n'a jamais eu ce problème, à garder en tête si la fonctionnalité
manette est testée sur ce poste.

### ⚠️ Point de vigilance : FPS/latence très dégradés sous Firefox

Observé en conditions réelles (caméra Basler acA1300-75gc, encodage matériel
`nvv4l2`, ~30 fps confirmés bout en bout jusqu'à MediaMTX) : **Firefox
affichait ~10 fps côté client, Edge ~25 fps sur le même flux, même poste**.
Le goulot n'était ni la caméra, ni le réseau, ni le serveur (déjà vérifiés à
ce stade) — c'est le décodage H.264/WebRTC côté navigateur qui varie
fortement d'un moteur à l'autre. **Avant de chercher un problème serveur sur
un FPS bas côté client, tester un autre navigateur (Edge/Chrome) en
premier.**

## 8. Fonctionnalités déjà en place

- **Réglages caméra réels** : panneau « Caméra », voir la section 10.
  (L'ancien *changement de caméra à chaud* — `GET /cameras` / `POST /camera` /
  `RTCRtpSender.replaceTrack` — a été **supprimé** : il n'énumérait que les
  nœuds `/dev/videoN`, absents sur GigE Vision, et le `POST` ne pouvait de
  toute façon pas atteindre une caméra détenue par un autre process.)
- **Manette (Gamepad API)** : lue **entièrement côté navigateur**
  (`navigator.getGamepads()`, voir `frontend/src/hooks/useGamepadState.ts` /
  `useTargetingMock.ts`) — pas de canal serveur dédié, ce qui simplifie le
  portage.
- **Suivi de cible réel (fil/objet)** : calculé dans le **pipeline de capture**
  (`mediamtx_publisher.py` + `tracking_link.py`/`tracker_server.py`, activé par
  `SERVER_TRACKING=1`), sur la frame brute avant encodage — donc **indépendant
  du navigateur** (la formule d'origine, « indépendant du serveur », vendait
  comme un avantage exactement ce qu'on a inversé : c'est la dépendance au
  navigateur qui posait problème pour un vrai gimbal). Moteur frontend
  (`useTracker.ts`) conservé en **repli** automatique ;
  le **gimbal simulé** (position qui glisse vers la consigne) tourne côté
  serveur et est **partagé entre tous les appareils connectés** (voir
  [`README.md`](../README.md)).
- **Tableau de bord télémétrie** : FPS, latence (compensée du décalage
  d'horloge Jetson/PC via `/time`), débit, gigue, pertes de paquets —
  panneau "Télémétrie" dans l'UI.

## 9. Vérifier l'indépendance au navigateur (suivi serveur)

Le but du suivi serveur est que la poursuite **survive au navigateur**. La
vérification n'est donc pas « est-ce que ça suit » mais « est-ce que ça suit
encore quand l'opérateur disparaît ».

```bash
# Publisher avec suivi (MediaMTX et server.py déjà lancés par ailleurs)
export SERVER_TRACKING=1
python mediamtx_publisher.py
```

1. **Référence** — désigner une cible mobile depuis un onglet. Le panneau
   « Suivi » doit afficher `moteur : serveur (pipeline de capture)` et
   `VERROUILLÉ`.
2. **Onglet en arrière-plan 60 s**, puis **onglet fermé**, puis **navigateur
   tué** (`pkill -f chrome`), puis **réseau du poste opérateur débranché** en
   pleine poursuite. Dans les quatre cas la poursuite doit continuer.
   Témoin indispensable : refaire le test 2 avec `SERVER_TRACKING=0` — la
   cadence de suivi doit alors s'effondrer (~1 Hz, `requestVideoFrameCallback`
   throttlé par le navigateur). C'est ce côte-à-côte qui prouve que le
   changement fait quelque chose.
3. **Observateur sans navigateur** : un petit client WS sur
   `/ws/gimbal` qui journalise `az`/`el` et l'intervalle entre mises à jour de
   `track_state`. Attention : cet observateur est lui-même un client, or
   `gimbal_broadcast_loop` ne fait glisser le gimbal que `if gimbal_clients:`
   — couper l'observateur et vérifier que `az`/`el` continuent d'évoluer
   confirme que c'est bien le **publisher** qui maintient la boucle.
4. **Non-régression du chemin vidéo** (le critère bloquant) : comparer le
   `fps=` de `ffmpeg.log` avec et sans suivi. Mesuré sur cet Orin NX avec la
   Basler acA1300-75gc (1280×1024) : **48 fps dans les deux cas**, suivi actif
   à ~17 Hz effectifs.
5. **Charge CPU** (`tegrastats`, ou `/proc/<pid>/stat`) : surcoût mesuré
   **+39 points de CPU** du process publisher pendant un suivi actif, **0**
   au repos (aucune ROI désignée ⇒ aucune copie de frame).
   ⚠️ Sans `cv2.setNumThreads(1)` (posé par `tracking_link.py`), OpenCV
   réveille une dizaine de threads pour un gain nul en temps de mur et le
   surcoût monte à **+66 points** — des cœurs volés à l'encodage x264
   logiciel. Si le suivi paraît soudain coûteux, vérifier d'abord ce réglage,
   puis la cadence effective (`Suivi : N Hz effectifs` dans les logs).

## Dépannage rapide

- **`RuntimeError: Impossible d'ouvrir la webcam`** : mauvais
  `WEBRTC_CAMERA_INDEX`, ou une autre app a déjà la caméra ouverte.
- **Le suivi reste « en acquisition » puis échoue** : ROI trop pauvre en
  texture (le moteur Objet exige de vrais coins ; le seuil absolu de
  `tracker_server.py::CORNER_LAMBDA_MIN_CV` refuse volontairement d'accrocher
  du bruit). Redésigner sur une zone contrastée.
- **`moteur : local` alors que `SERVER_TRACKING=1`** : le publisher n'est pas
  connecté à `/ws/gimbal` (voir `MEDIAMTX_TRACK_WS_URL` — le port par défaut
  suit `WEBRTC_PORT`), ou le transport vidéo n'est pas MediaMTX.
- **`pip install` échoue en compilant `opencv-python`** : installer les outils
  de build (`sudo apt install -y build-essential cmake`) et relancer. (`av`
  n'est plus une dépendance — cette étape a disparu, voir la note en tête de
  document.)
- **Bloqué sur `connecting`** : voir le point mDNS ci-dessus ; vérifier aussi
  qu'aucun pare-feu ne bloque le port 8080 ou les ports UDP éphémères
  ICE/RTP.
- **Le flux se fige après un changement de caméra** : bug connu et corrigé
  (discontinuité de timestamp lors du `replaceTrack` — voir
  l'historique de `server.py::switch_camera`) ; si ça se reproduit, un rechargement de page rétablit la connexion immédiatement (le
  serveur a bien la bonne caméra active, seul l'envoi RTP de cette connexion
  s'est arrêté).
- **Plantage/redémarrage sous charge** : résolution/fps trop élevés pour l'encodage logiciel disponible — redescendre
  la résolution/fps (`WEBRTC_CAMERA_WIDTH`/`HEIGHT`/`FPS`) et retester
  progressivement plutôt que de viser haut d'emblée.

## Critères d'acceptation

- Le serveur démarre et affiche `Écoute sur 0.0.0.0:8080 (source vidéo:
  camera)` dans les logs.
- `curl http://localhost:8080/time` renvoie un JSON `{"epoch_ms": ...}`.
- `http://<ip-du-jetson>:8080` depuis un autre appareil du LAN affiche le
  flux de la webcam, `connectionState` → `connected` (candidats `host`
  uniquement, sans STUN/TURN).
- Le sélecteur de caméra (haut gauche) liste la webcam USB branchée.
- Latence mesurée affichée en direct dans le panneau Télémétrie, cohérente
  avec un réseau Ethernet local (quelques dizaines de ms à ~150ms est sain).
  La mesure lit l'horodatage incrusté dans l'image, compensé du décalage
  d'horloge Jetson/poste (voir `frontend/src/hooks/useClockOffset.ts`).
- Avec `SERVER_TRACKING=1` : cible désignée, **navigateur tué**, le gimbal
  continue de suivre ; et le `fps=` d'ffmpeg est inchangé par rapport au même
  essai sans suivi (voir section 9).

## 10. Réglages caméra (exposition, gain, balance des blancs)

Le panneau « Caméra » de l'interface pilote les vrais réglages du capteur.
Trois points structurants, à connaître avant de déboguer :

### La caméra n'est pas dans `server.py`

Elle est détenue par `mediamtx_publisher.py`, un **process séparé**. Les
réglages passent donc par `/ws/gimbal` — le seul canal qui traverse la
frontière de process — et **pas** par une API HTTP : `server.py` n'a aucun
accès au matériel.

```
panneau (useCameraLink.ts)
   → server.py        liste blanche de ~11 clés logiques + mémorisation carte
   → server_link.py   un seul socket, partagé avec le suivi
   → camera_link.py   thread dédié ~10 Hz, réconciliation au NIVEAU sur `seq`
   → basler_camera.py écritures GenICam sous verrou
```

Seules des **clés logiques** circulent (`exposure_time`, `gain`, `wb_red`…),
jamais de noms GenICam bruts : c'est ce qui rend *impossible* qu'un client
bogué écrive `Width`. Une géométrie qui change sous ffmpeg cisaillerait le flux
définitivement (octets bruts réinterprétés aux mauvaises dimensions) — un garde
(`_assert_geometry_unchanged`) transforme ce mode de défaillance muet en erreur
bruyante après chaque lot d'écritures.

Les écritures ne sont **jamais** faites depuis la boucle vidéo : une écriture
GVCP part sur le réseau et peut bloquer jusqu'au timeout de contrôle si un
paquet est perdu, ce qui creuserait un trou de plusieurs centaines de
millisecondes dans le flux.

### SFNC 2.x vs 1.x : deux noms pour un même réglage

| Réglage | SFNC 1.x (GigE classique, acA1300-75gc) | SFNC 2.x (USB3, ace 2) |
|---|---|---|
| Temps d'exposition | `ExposureTimeAbs` | `ExposureTime` |
| Gain | `GainRaw` (DN entiers) | `Gain` (dB) |
| Cadence | `AcquisitionFrameRateAbs` | `AcquisitionFrameRate` |
| Limite auto-expo | `AutoExposureTimeAbsUpperLimit` | `AutoExposureTimeUpperLimit` |
| Cible auto | `AutoTargetValue` (0..255) | `AutoTargetBrightness` (0..1) |

pypylon expose les **deux** noms sur toute caméra : celui qui n'existe pas côté
firmware est un `PlaceholderParameter` générique qui lève dès qu'on y touche.
Le discriminant du résolveur est **`IsAvailable()`**, pas `IsWritable()` —
`ExposureTime` n'est pas inscriptible tant que `ExposureAuto == Continuous`, et
un résolveur qui se fierait à l'inscriptibilité retomberait alors sur le nom de
l'autre convention, donc sur un placeholder, donc sur une exception, dans un
état parfaitement valide. L'inscriptibilité est vérifiée séparément, à
l'écriture.

Conséquence pratique : **les unités ne sont pas comparables** entre conventions
(dB vs DN, bornes séparées par plusieurs ordres de grandeur). Le panneau lit
unité et bornes sur la caméra et les affiche telles quelles. Un capteur
**monochrome** n'a aucune balance des blancs : la section disparaît au lieu
d'être grisée. Le nom GenICam réellement retenu est remonté dans le rapport,
pour qu'un comportement inattendu se diagnostique sans relire le code.

`BalanceRatioSelector` mérite une mention : c'est un état **global** du node
map, pas un argument. Un `Selector=Red; SetValue` entrelacé avec un
`Selector=Blue; GetValue` lit ou écrit silencieusement le mauvais canal —
sélecteur et accès tiennent donc sous un seul verrou, en lecture comme en
écriture.

### Règle exposition ↔ cadence

Une exposition plus longue que la période d'image **divise en silence la cadence
réelle de la scène** (et ajoute du flou de bougé, ce qui dégrade le suivi) : tous
les affichages de fps continuent d'indiquer la cadence de *livraison*, inchangée,
parce que la boucle vidéo est cadencée par la contre-pression d'ffmpeg — pas par
la caméra (`read()` rend une copie de la dernière frame, ~48 tours/s pour une
caméra à 30 fps, voir section 9).

L'exposition est donc plafonnée à **0,95 × la période d'image**, à **trois
endroits** — sinon le plafond est contournable :

1. le `max` rapporté au curseur (sinon l'UI offrirait une plage refusée ensuite) ;
2. l'écriture elle-même ;
3. `AutoExposureTimeUpperLimit` — **le plus facile à oublier** : sans lui, il
   suffit d'activer l'auto-exposition et d'entrer dans une pièce sombre pour que
   la caméra dépasse la période d'image toute seule.

La case « étendre au-delà de la cadence » lève le plafond en connaissance de
cause. Le plafond s'adosse à la cadence **demandée**, pas à
`ResultingFrameRate` : celle-ci baisse justement quand l'exposition monte, donc
un plafond qui s'y adosserait se refermerait sur lui-même.

### Diagnostic GVSP (le piège 8000 vs 1440)

Le bloc CAPTEUR affiche la cadence **demandée / possible / mesurée**. La
*mesurée* compte les frames **neuves** reçues du capteur : le fps côté navigateur
ne peut pas la montrer, il compte les doublons de la boucle vidéo.

La taille de paquet GVSP par défaut des caméras Basler (souvent **8000**, des
jumbo frames) dépasse le MTU 1500 de la plupart des interfaces. Chaque paquet
est alors fragmenté/perdu, les retransmissions s'accumulent et le capteur
plafonne très en dessous du fps demandé. Mesuré sur ce Jetson avec un adaptateur
USB-Ethernet `ax88179_178a` (pas de jumbo frames) : **~11 fps livrés pour 30
demandés**, revenus à **~29,6** avec `WEBRTC_BASLER_PACKET_SIZE=1440`.

Quand `fps_measured < 0,9 × fps_resulting`, le panneau avertit explicitement et
affiche la taille de paquet — le piège se diagnostique donc depuis l'interface,
sans relire le code. Vérifier alors le MTU de l'interface :

```bash
ip link show <interface> | grep mtu
```

### Persistance et cycle de vie

Les réglages sont mémorisés dans `camera_settings.json`
(`CAMERA_SETTINGS_FILE`) et réappliqués au démarrage : un redémarrage de
`server.py` **ou de la carte** ne ramène pas l'exposition aux défauts. C'est
pourquoi le retour aux défauts est un **drapeau explicite** sur le fil
(`reset: true`) et non « paramètres vides » : au redémarrage du serveur la
commande repart à `seq:0, params:{}`, et sans ce drapeau le publisher
réappliquerait les défauts en silence, annulant les réglages de l'opérateur.

Tuer le publisher grise les contrôles (`camera_link` faux) mais **conserve** la
commande, réappliquée automatiquement à son retour. Il n'y a volontairement
**pas** de chien de garde « commande orpheline » comme pour le suivi
(`TRACK_ORPHAN_S`) : ce garde est juste pour une ROI, faux pour une exposition,
qui doit persister.

### Vérification sur le matériel

```bash
export WEBRTC_CAMERA_BACKEND=basler
python mediamtx_publisher.py
```

1. **Rapport de capacités** — le bloc CAPTEUR doit se remplir (modèle, série,
   résolution). Sur la acA1300-75gc, les logs du publisher doivent montrer la
   résolution de `ExposureTimeAbs`/`GainRaw` (le chemin **SFNC 1.x**, celui qui
   pourrirait sans test réel).
2. **Exposition et gain** — les faire varier et **vérifier visuellement
   l'image**. Le curseur doit être grisé quand l'auto correspondant est sur
   *Continu*.
3. **Plafond, y compris via l'auto** — activer l'auto-exposition dans le noir :
   `AutoExposureTimeUpperLimit` doit rester sous la période d'image.
4. **Cadence** — `fps_measured` doit rester ≈ `fps_resulting` pendant toute la
   manipulation, et le `fps=` d'ffmpeg (`mediamtx_test/ffmpeg.log`) ne doit pas
   bouger.
5. **Cycle de vie** — tuer le publisher : contrôles grisés, commande conservée.
   Le relancer : réglages réappliqués automatiquement. Redémarrer `server.py` :
   les réglages **ne doivent pas** revenir aux défauts.
6. **Multi-onglets** — deux onglets voient le même état ; un onglet ouvert en
   cours de session reçoit l'instantané immédiatement (pas au bout de 0,5 s).
7. **Persistance** — redémarrage complet de la carte : les derniers réglages
   sont réappliqués.
