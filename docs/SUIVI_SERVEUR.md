# Suivi (tracking) côté serveur — plan (LIVRÉ)

> **État : implémenté.** `tracker_server.py` (moteurs), `tracking_link.py`
> (thread de suivi), `server_link.py` (client WS), câblage dans
> `mediamtx_publisher.py`, commandes et fermeture de boucle dans `server.py`,
> bascule dans `TargetingHud.tsx`. Ce document garde le raisonnement
> d'architecture ; les écarts constatés à l'implémentation sont signalés en
> ligne ci-dessous.
>
> ⚠️ **Écart depuis** (voir `PANNEAU_CAMERA.md`) : le client WebSocket a été
> **sorti** de `TrackingLink` dans un `server_link.ServerLink` partagé, pour que
> le pilotage caméra (`camera_link.py`) emprunte le même socket. `TrackingLink`
> ne connaît plus qu'un `Slot` (`publish()` pour émettre, un callback pour
> recevoir) et n'a donc plus qu'un seul thread, celui du suivi. Deux
> changements de comportement au passage : la réception diffuse le dict
> **complet** à tous les participants (l'ancienne version jetait tout ce qui
> n'avait pas de `track_command`, ce qui rendait `camera_command` invisible), et
> l'émission scrute à **cadence fixe** (elle dépendait de la cadence de suivi,
> qui n'existe plus quand le suivi est coupé alors que la caméra doit continuer
> de rapporter son état). Le repli sur le moteur local ne dépend plus du
> transport vidéo : il n'y en a plus qu'un.

Complète `ROADMAP.md` (Épic 6, ligne « Suivi serveur dans le pipeline de
capture ») : ce document détaille **où** ce suivi doit tourner, **comment**
il s'intègre à l'architecture existante sans la casser, et **ce qu'il faut
livrer**.

## Contexte

Le suivi de cible tourne aujourd'hui entièrement côté frontend
(`frontend/src/lib/trackers/{flowTracker,lineTracker}.ts`), sur la vidéo
affichée — voir `useTracker.ts`. C'est listé comme « fait » dans
`ROADMAP.md` (Épic 6), qui prévoit ensuite explicitement de porter la
perception côté serveur, en amont de l'encodage, en réutilisant l'approche
détection de ligne / LK. `server.py` désigne déjà son état de gimbal simulé
comme « l'ancrage pour brancher un vrai driver gimbal » — un vrai gimbal a
besoin d'une source de suivi qui ne dépend pas du navigateur d'un opérateur
(latence de décodage, onglet en arrière-plan qui throttle
`requestAnimationFrame`/`requestVideoFrameCallback`).

But : un suivi fiable, indépendant du client, qui n'ajoute pas de latence
perceptible au chemin vidéo, et qui réutilise au maximum ce qui existe déjà
(protocole `/ws/gimbal`, algorithmes de suivi déjà réglés, conventions de
config par variable d'environnement).

## Décision d'architecture : où fait tourner le suivi

**Dans `mediamtx_publisher.py`, pas dans `server.py`.**

Ce process a déjà la frame brute pré-encodage entre les mains, dans sa
boucle `cap.read()` (`mediamtx_publisher.py::main()`) — aucune vidéo à faire
transiter en plus. Le mettre dans `server.py` l'exposerait aux mêmes pics de
charge que les requêtes HTTP/WS et le proxy WHEP (tout dans une seule boucle
asyncio) ; le garder dans `mediamtx_publisher.py` isole la boucle
temps-sensible (capture → suivi → encodage) de tout le reste.

**Le suivi ne doit jamais bloquer la boucle d'encodage.** La boucle est
synchrone : `read()` → `draw_timestamp()` → `write()` vers ffmpeg.

> ⚠️ **Correction constatée à l'implémentation** : cette boucle n'est **pas
> « cadencée à `FPS` »** — il n'y a aucun `sleep`, aucune horloge. Sur le chemin
> USB, `cap.read()` bloque au rythme du pilote V4L2, ce qui *simule* un
> cadençage. Sur le chemin Basler/blaze, `read()` rend immédiatement une copie
> de la dernière frame (`basler_camera.py`) et ne bloque JAMAIS : la boucle
> tourne à la vitesse de la contre-pression `stdin` d'ffmpeg (~48 tours/s
> mesurés pour une caméra à 30 fps) et republie des frames dupliquées. Le
> cadencement du suivi ne peut donc rien supposer de la boucle de capture :
> c'est `TrackingLink.submit()` qui porte la horloge monotone et borne les
> copies à `MEDIAMTX_TRACK_HZ`.

Le suivi tourne dans un **thread séparé**, avec un
« dernier cadre » partagé (verrou léger, sémantique *remplace, ne file pas* —
pas de queue qui s'accumule) : le thread de capture continue d'écrire vers
ffmpeg sans jamais attendre le thread de suivi ; le thread de suivi traite la
frame la plus récente disponible dès qu'il est libre, à sa propre cadence
(pas besoin de suivre à `FPS` exact — le gimbal glisse à vitesse angulaire
finie, 15-20 Hz de suivi est largement suffisant).

## Algorithme : réutiliser l'approche existante, pas la réécrire

Porter les deux moteurs déjà conçus et réglés côté frontend
(`lineTracker.ts`, `flowTracker.ts`), mais **implémentés avec les fonctions
OpenCV vectorisées** plutôt que des boucles Python pixel-par-pixel (qui
seraient lentes sans le JIT du navigateur) :

- **Fil/ligne** : `cv2.Sobel`/`cv2.Scharr` pour les gradients (remplace le
  scan de gradient maison), ajustement de l'axe principal en numpy (remplace
  la PCA maison), même logique de bornes = étendue réellement détectée + EMA
  sur angle/extrémités (mêmes constantes de réglage que `lineTracker.ts` :
  `EDGE_MIN`, `MIN_INLIERS`, `EMA_A`, `EMA_END`).
- **Objet** : `cv2.goodFeaturesToTrack` (remplace `detectCorners` maison) +
  `cv2.calcOpticalFlowPyrLK` (contrôle forward-backward et statut de suivi
  intégrés — remplace `lk()`/`FB_MAX` maison), translation/échelle médianes
  en numpy (même logique que `medianScale`/`kept` dans `flowTracker.ts`).
- Même résolution de traitement que le frontend (`PROC_W = 480`) pour un
  coût CPU comparable et un comportement cohérent entre les deux moteurs.

Fichier proposé : `tracker_server.py` (nouveau, à la racine, même style que
`basler_camera.py`/`latency_overlay.py`) — deux classes `LineTrackerCV` /
`FlowTrackerCV` avec la même interface `init(gray, w, h, roi)` /
`update(gray, w, h)` que côté frontend, pour rester du code miroir facile à
comparer/maintenir en parallèle du TS.

## Protocole : réutiliser `/ws/gimbal` tel quel, pas de nouvelle API

`server.py::ws_gimbal` accepte déjà `{cmd:"track", mode, status, point,
line, box, angle, score}` de **n'importe quel client** — générique, il ne
sait pas que ça vient d'un navigateur. Donc :

- `mediamtx_publisher.py` se connecte en **client WebSocket** à
  `ws://localhost:{WEBRTC_PORT}/ws/gimbal` (via `aiohttp.ClientSession`,
  déjà une dépendance du projet — dans son propre thread avec sa propre
  boucle asyncio, pour ne pas toucher à la boucle sync de capture) et envoie
  les mêmes messages `cmd:"track"` que le frontend envoie aujourd'hui.
  *(Depuis : ce client vit dans `server_link.py` et est partagé avec le
  pilotage caméra — un seul socket, N participants, un `hello` par rôle.)*
  **Aucun changement requis côté `server.py` pour recevoir ça.**

- Ce qui manque : un moyen pour l'opérateur de désigner la ROI et de la
  faire parvenir jusqu'au publisher. Ajouter à `ws_gimbal` deux commandes
  minces : `cmd:"start_track" {mode, box, axes, base}` (tout en
  VIDÉO-normalisé) et `cmd:"stop_track"`, qui
  mettent à jour un petit état partagé (`track_command`) rediffusé par
  `gimbal_broadcast_loop` (même patron que `track_state`) à tous les clients
  connectés — le publisher, qui écoute la même socket, réagit à ce champ
  pour démarrer/arrêter son propre moteur avec la ROI reçue.

- Côté frontend : la bascule vit dans **`TargetingHud.tsx`** (et non dans
  `useTracker.ts`, qui ne gagne qu'un paramètre `enabled`) — c'est lui qui
  possède `selectHandlerRef`, `onRemoteTrack` et le drapeau de moteur local.
  Quand le suivi serveur est actif : ne plus instancier
  `FlowTracker`/`LineTracker`, envoyer `start_track`/`stop_track`, et
  continuer de **consommer** `track_state` du broadcast existant pour dessiner
  le réticule. Le chemin d'affichage exact, déjà en place et inchangé, est
  `useGimbalLink` → `onRemoteTrack` → `trackGeometryToStage` →
  `feedRemoteTrack` → `TargetOverlay` ; la SEULE chose à changer est que
  l'onglet qui désigne ne se marque plus comme « contrôleur local »
  (`localEngineRef` reste faux), pour afficher la diffusion du serveur comme
  n'importe quel autre onglet.
- Le moteur local reste le **repli**, choisi dynamiquement sur le champ
  `track_engine` du broadcast (pas de variable de build ni d'endpoint de
  config : la question est « un moteur serveur est-il VIVANT maintenant »,
  qu'un `GET /config` ne saurait pas exprimer).

### Fenêtre d'acquisition — piège à contractualiser

Entre `start_track` et le premier résultat, le serveur diffuse encore
`status:"idle"`, que `feedRemoteTrack` traduit en « compensation désactivée » —
soit exactement ce que l'onglet vient d'activer de façon optimiste. L'onglet
contrôleur ne voyait jamais ce cas auparavant, puisqu'il supprimait tous les
messages distants. Retenu : **garde côté frontend** (`pendingStartRef` ignore
les `idle` jusqu'au premier vrai résultat, avec expiration à 3 s → échec
d'acquisition). Écarté : faire émettre `status:"lost"` par le backend dès
`start_track` — ça marche, mais afficher « CIBLE PERDUE » pendant une
acquisition normale est alarmant et faux. Les deux s'excluent.

### Fermeture de la boucle gimbal — côté serveur

Absent du plan d'origine, indispensable à l'objectif : si le navigateur reste
celui qui convertit le point suivi en consigne (`stepTrack` → `{cmd:"set"}`),
un onglet fermé ou en arrière-plan casse encore la boucle, suivi serveur ou
pas. `gimbal_broadcast_loop` dérive donc `set_az`/`set_el` directement de
`track_state.point`, avec le filtre d'axes porté du frontend (`base` voyage
dans `start_track`). Corollaire : `cmd:"set"` est **ignoré** pendant un suivi
actif — sinon l'onglet renvoie un écho de ~40 ms de retard de la position que
le serveur vient lui-même de calculer, soit une boucle de réaction fermée à
travers le réseau. Conséquence visible : les flèches/le stick ne déplacent plus
le gimbal pendant un suivi (reprendre la main = arrêter le suivi).

### Dépendance implicite à assumer

`gimbal_broadcast_loop` n'exécute son corps que `if gimbal_clients:`. Sans
aucun client WebSocket, le gimbal ne glisse pas du tout. L'indépendance au
navigateur tient donc au fait que **le publisher est lui-même un client** de
`/ws/gimbal` — vrai par construction ici, mais à tester explicitement (couper
tous les onglets et vérifier que `az`/`el` continuent d'évoluer).

## Déploiement / configuration

- Nouvelle variable d'env pour `mediamtx_publisher.py` :
  `SERVER_TRACKING=1` (défaut désactivé, comportement actuel inchangé —
  même prudence que `WEBRTC_HW_ENCODER`).
- Aucune nouvelle dépendance : `opencv-python` et `aiohttp` sont déjà dans
  `requirements.txt`.

## Validation

1. **Non-régression du chemin vidéo** : mesurer l'intervalle entre
   écritures `stdin.write()` vers ffmpeg avec le thread de suivi actif vs
   inactif — doit rester stable (le thread de suivi ne doit jamais faire
   attendre la boucle de capture/encodage).
2. **Charge CPU** : `tegrastats`/`htop` avec suivi serveur actif, comparer
   au suivi frontend (même méthodologie que `ORIN_NANO.md`).
3. **Latence de la boucle gimbal** : comparer le délai cible→consigne
   gimbal avec suivi frontend vs serveur, en particulier avec un onglet
   navigateur mis en arrière-plan (cas où le suivi frontend actuel décroche,
   throttlé par le navigateur — le suivi serveur ne doit pas être affecté).
4. **Cohérence multi-spectateurs** : plusieurs onglets connectés doivent
   voir le même suivi, peu importe lequel a désigné la ROI (déjà garanti
   par l'état partagé existant, à revérifier avec la source serveur).

## Livrables (à transformer en stories `ROADMAP.md`, Épic 6)

1. `tracker_server.py` — moteurs Fil/Objet en OpenCV vectorisé (port de
   `lineTracker.ts`/`flowTracker.ts`).
2. `mediamtx_publisher.py` — thread de suivi (dernier-cadre partagé) +
   client WS vers `/ws/gimbal`, activé par `SERVER_TRACKING`. *(Le client WS
   est depuis dans `server_link.py`, partagé avec `camera_link.py`.)*
3. `server.py` — `cmd:"start_track"`/`"stop_track"` dans `ws_gimbal` +
   rediffusion dans `gimbal_broadcast_loop`.
4. `useTracker.ts` (frontend) — bascule serveur/local selon capacité
   annoncée par le serveur, sans changer le rendu du réticule.
5. `ROADMAP.md` — éclater la story « Suivi serveur dans le pipeline de
   capture » en sous-stories ci-dessus ; `ORIN_NANO.md` —
   section de vérification (méthodologie du point Validation ci-dessus).
