# MediaMTX — flux partagé sans ré-encodage

Seul transport vidéo de l'app. MediaMTX relaie un flux déjà encodé (RTSP en
entrée côté publisher, WebRTC/WHEP en sortie côté spectateurs) sans le
ré-encoder : le coût d'encodage reste fixe, quel que soit le nombre de
spectateurs. Il a remplacé le pipeline `/offer` (aiortc, un `RTCPeerConnection`
donc un encodage H.264 logiciel **par spectateur**) et le mode JPEG/WS, tous
deux supprimés : ils passaient par OpenCV/V4L2 et ne pouvaient pas voir une
caméra GigE Vision.

Déploiement complet sur la cible : [`ORIN_NANO.md`](ORIN_NANO.md).

## Installation (sans sudo, sans toucher au système)

```bash
# MediaMTX (release officielle GitHub, arm64)
curl -sL -o mediamtx.tar.gz \
  https://github.com/bluenviron/mediamtx/releases/download/v1.19.2/mediamtx_v1.19.2_linux_arm64.tar.gz
tar xzf mediamtx.tar.gz   # binaire "mediamtx" + config "mediamtx.yml" par défaut
```

La config par défaut de `mediamtx.yml` suffit : RTSP (`:8554`, requis pour
l'ingestion ffmpeg ci-dessous) et WebRTC/WHIP/WHEP (`:8889`) sont déjà activés.
Lancement au premier plan, comme le reste de ce projet : `./mediamtx mediamtx.yml`.

## Publisher ffmpeg — encoder une seule fois

Réglages x264 `ultrafast`/`zerolatency`/`Baseline`/level 3.1 — ceux que
`mediamtx_publisher.py` utilise (`_encoder_args`). Commandes brutes, utiles
pour valider la tuyauterie RTSP sans dépendance Python :

```bash
# Passe 1 — source synthétique (valide la tuyauterie sans caméra)
ffmpeg -re -f lavfi -i "testsrc2=size=1920x1080:rate=30" \
  -c:v libx264 -preset ultrafast -tune zerolatency -profile:v baseline -level 3.1 \
  -pix_fmt yuv420p -g 60 \
  -f rtsp -rtsp_transport tcp rtsp://localhost:8554/cam

# Passe 2 — webcam USB, capture directe (MJPG : vérifier le support via
# `v4l2-ctl -d /dev/video0 --list-formats-ext`)
ffmpeg -f v4l2 -input_format mjpeg -video_size 1920x1080 -framerate 30 -i /dev/video0 \
  -c:v libx264 -preset ultrafast -tune zerolatency -profile:v baseline -level 3.1 \
  -pix_fmt yuv420p -g 60 \
  -f rtsp -rtsp_transport tcp rtsp://localhost:8554/cam
```

⚠️ `/dev/video0` ne peut être ouvert que par un seul process à la fois : cette
commande et `mediamtx_publisher.py` sont mutuellement exclusifs sur la caméra.

## Horodatage en pixels (latence/FPS côté navigateur)

La capture directe ci-dessus ne dessine aucun horodatage dans les frames :
`useLatencyTelemetry.ts` (côté navigateur) décode un horodatage en pixels
incrusté *avant* l'encodage (voir `latency_overlay.py`) — sans lui,
latence/FPS/graphique restent vides (bitrate/jitter/pertes continuent de
fonctionner : ceux-là viennent de `getStats()` WebRTC, pas des pixels).

[`mediamtx_publisher.py`](../mediamtx_publisher.py) réintroduit cet horodatage :
il capture la caméra (OpenCV ou pypylon) et dessine l'overlay
(`latency_overlay.draw_timestamp`), puis **lance et alimente lui-même** un
process `ffmpeg`. ffmpeg reste seul à faire l'encodage H.264 — le patron
« encoder une fois » n'est pas affecté, seul le dessin de l'overlay
(négligeable en CPU) s'ajoute :

```bash
python mediamtx_publisher.py
```

`draw_timestamp` s'applique aussi à la mire synthétique
(`WEBRTC_CAMERA_BACKEND=testpattern`) — c'est pourquoi la mire est générée en
Python plutôt qu'avec le `testsrc2` d'ffmpeg, qui laisserait la télémétrie vide.

Encodeur configurable via `WEBRTC_HW_ENCODER` (`""` par défaut = logiciel
x264 identique à ci-dessus, `nvv4l2` sur Jetson — voir
[`ORIN_NANO.md`](ORIN_NANO.md)), avec repli automatique sur logiciel si
l'encodeur matériel choisi ne démarre pas. Variables d'environnement
disponibles : voir [`README.md`](../README.md#mediamtx--capture-caméra).

C'est cette variante (avec horodatage) qui doit tourner en usage réel.

Avertissement x264 attendu et sans conséquence (`frame MB size (120x68) >
level limit (3600)`, `MB rate (...) > level limit (...)`) : le `level 3.1`
imposé est en réalité trop bas pour 1080p30, comportement connu et inchangé.

## Validation — page de test WHEP intégrée

```
http://<ip-de-la-machine>:8889/cam
```

Même point de vigilance mDNS que pour la console si l'accès se fait depuis un
autre poste du LAN (voir [`ORIN_NANO.md`](ORIN_NANO.md) section 7).

## Résultats mesurés

- **1 spectateur (caméra réelle)** : image affichée, latence perçue minime.
- **2-3 spectateurs simultanés (page WHEP)** : CPU **plat** — seul le coût de
  l'encodage ffmpeg, indépendant du nombre de spectateurs.
- **Comparaison avec l'ancien mode `/offer`** (même caméra, 2-3 onglets
  simultanés) : **163 % CPU** relevés (`top`) pour `server.py`, contre un coût
  plat côté MediaMTX/ffmpeg. `/offer` payait un encodage H.264 logiciel complet
  par spectateur, MediaMTX un seul, quel que soit N.
