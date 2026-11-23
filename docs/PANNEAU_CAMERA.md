# Panneau Caméra réel (Basler ace 2) + suppression des transports morts — plan

> **État : implémenté.** Rédigé après analyse du code réel ; les constats
> marqués « vérifié » l'ont été sur le dépôt courant. Complète `ROADMAP.md`
> ÉPIC 2 (lignes « Exposer les vrais réglages caméra » et « Panneau Caméra
> réel »), dont il corrige au passage une hypothèse fausse. Ce document garde le
> raisonnement d'architecture ; les écarts constatés à l'implémentation sont
> signalés ci-dessous.
>
> **Écarts à l'implémentation :**
>
> * **« L'auto gagne » veut dire IGNORER le manuel du même lot**, pas
>   l'appliquer quand même. Le plan disait seulement « si l'auto est demandé
>   explicitement, il gagne » ; écrire ensuite la valeur manuelle échoue
>   (le nœud n'est plus inscriptible) et l'opérateur voit une erreur pour un
>   réglage qu'il vient lui-même de rendre inopérant. `exposure_upper` et
>   `auto_target` restent écrits : ils sont *à* l'auto, pas contre lui.
> * **`camera_reset` revient à un instantané pris à l'ouverture**, pas à
>   `UserSetLoad("Default")` : ce dernier remettrait aussi `Width`/`Height`/
>   `GevSCPSPacketSize`, donc changerait la géométrie sous ffmpeg (flux
>   cisaillé) et rétablirait les jumbo frames de 8000 octets qui plafonnent le
>   fps.
> * **Le plafond d'exposition s'adosse à la cadence DEMANDÉE**, pas à
>   `ResultingFrameRate` : celle-ci baisse quand l'exposition monte, donc un
>   plafond qui s'y adosserait se refermerait sur lui-même à chaque écriture.
> * **`_is_available()` a des replis** : le plan supposait `IsAvailable()`
>   disponible tel quel. Selon la version des bindings il peut manquer, et un
>   `PlaceholderParameter` peut lever au lieu de répondre — d'où
>   `IsAvailable()` → `IsReadable() or IsWritable()` → indisponible.
> * **`Slot.bind()`** s'est ajouté à `ServerLink` : le participant se construit
>   *avec* son slot, donc son callback de réception (une méthode liée) n'existe
>   pas encore au moment du `register()`.
> * **Les 22 tests existants mentionnés en vérification n'existent pas** dans le
>   dépôt (`t_server`/`t_legacy`/`t_link` sont absents). La non-régression du
>   suivi a donc été vérifiée par un test écrit pour l'occasion : désigner →
>   verrouiller → arrêter → redésigner, dans les deux modes (Fil et Objet), à
>   travers le vrai `server.py` et le `ServerLink` refactoré.

## Contexte

La prochaine caméra sera une **Basler ace 2 GigE**, unique, et **MediaMTX** sera le seul transport. Le panneau « Caméra » actuel n'expose que deux sélecteurs devenus inutiles — et, vérification faite, **déjà non fonctionnels** sur le montage réel :

- `camera_devices.list_cameras()` n'énumère que les nœuds `/dev/videoN` (V4L2). Une Basler GigE n'en a aucun → le sélecteur affiche « — aucune caméra — ».
- `POST /camera` renvoie **HTTP 400** dans le déploiement normal (`VIDEO_SOURCE` vaut `testpattern` faute de `WEBRTC_SOURCE`), et ne pourrait de toute façon pas atteindre la caméra : celle-ci est détenue par **`mediamtx_publisher.py`, un AUTRE process**. `server.py` n'importe même pas `basler_camera`.

Le commentaire d'en-tête du panneau (`CameraPanel.tsx:13-18`) dit d'ailleurs qu'il remplaçait des curseurs d'optique fictifs « en attendant les vrais réglages ». `ROADMAP.md:57` planifie exactement ce travail — mais annonce « via l'API serveur », ce qui est **impossible** pour la raison ci-dessus.

Objectif : supprimer les transports morts, et remplacer le panneau par les **vrais réglages** (exposition, gain, balance des blancs) plus une **lecture d'identité/santé** du capteur.

## Deux prémisses corrigées à la vérification

**1. La longue exposition ne désynchronise PAS l'horodatage.** Ce risque avait été annoncé en cours d'analyse ; il n'existe pas sur cette architecture. `BaslerCameraCapture.read()` ne bloque jamais (il rend une copie de la dernière frame), donc la boucle est cadencée par la **contre-pression d'ffmpeg**, pas par la caméra : ~48 tours/s mesurés pour une caméra à 30 fps (`ORIN_NANO.md`, section 9). Baisser l'acquisition ne prive donc pas ffmpeg.

Le vrai problème d'une exposition trop longue est plus simple et tout aussi gênant : elle **divise en silence la cadence réelle de la scène** (et ajoute du flou de bougé, ce qui dégrade le suivi) pendant que tous les affichages de fps continuent d'indiquer ~48. Le plafonnement reste donc la bonne décision — pour cette raison-là.

À noter au passage : `-framerate 30` alors qu'ffmpeg ingère ~48 fps fait courir le temps média ~1,6× plus vite que l'horloge murale. **Défaut préexistant**, sans rapport avec la caméra → ticket séparé (`-use_wallclock_as_timestamps`), surtout pas dans ce lot, sinon toute régression de latence devient inattribuable.

**2. `IsWritable()` est le mauvais discriminant SFNC 1.x/2.x pour l'exposition.** `_frame_rate_node()` s'en sort parce qu'il est appelé juste après `AcquisitionFrameRateEnable.SetValue(True)`. Copier ce patron pour l'exposition serait un bug : **`ExposureTime` n'est pas inscriptible tant que `ExposureAuto == Continuous`**, donc le résolveur retomberait sur `ExposureTimeAbs` — un `PlaceholderParameter` sur une ace 2 → exception, dans un état parfaitement valide. Le discriminant doit être **`IsAvailable()`** (nœud réel vs placeholder), l'inscriptibilité étant vérifiée séparément au moment de l'écriture.

## Décisions actées

| Sujet | Choix |
|---|---|
| Transports | Supprimer le sélecteur **et** les chemins morts (`/offer`, `/ws/video`) |
| Paramètres | Exposition + gain (manuel), auto-expo/auto-gain (+ cible), balance des blancs. **Pas** la cadence |
| Moment | Construire **maintenant** sur la acA1300 — elle exerce justement le chemin SFNC 1.x |
| Exposition | **Plafonner** à ~0,95 × période d'image, avec échappatoire « étendre » |
| Persistance | Réglages **mémorisés sur la carte**, réappliqués au démarrage |

---

## Phase 1 — Supprimer les transports morts (frontend d'abord, puis backend)

Ordre imposé : supprimer `/offer` avant que le frontend cesse de l'appeler casserait le dev.

**Frontend.** Reloger `ConnectionState` (de `useWebRtcConnection.ts` vers `useMediaMtxConnection.ts`) — **7 importateurs**, dont `styleguide/sections/Components.tsx`, facile à rater et qui casse le build (deux entrées compilées). Supprimer le type `VideoMode` (déclaré dans `CameraPanel.tsx:6`). Dans `App.tsx` : supprimer `WebRtcVideoMode` et `JpegWsVideoMode`, et **remonter les hooks de `MediaMtxVideoMode` directement dans `App()`** — sans commutation de mode, `VideoTelemetry`/`EMPTY_TELEMETRY`/`VideoModeContentProps` et les effets de remise à zéro n'existent plus que pour ça (~90 lignes). Supprimer `useWebRtcConnection.ts`, `useJpegWsVideo.ts`, `JpegVideoCanvas.tsx`, `useCameraList.ts`. Simplifier `TargetingHud` (le garde `videoMode === 'mediamtx'`, l'effet de changement de transport, la prop `engineNote` — **et son type dans `CompensationPanelProps`**, sinon c'est du code mort silencieux). Nettoyer `vite.config.ts`.

**Backend.** Retirer de `server.py` : `/offer`, `/ws/video`, `/cameras`, `/camera` et tout leur support (`pcs`, `relay`, `video_track`, `jpeg_*`, `wait_for_ice_gathering_complete`, la tâche jpeg dans `on_startup`, le teardown correspondant), plus les variables d'env devenues mortes **côté `server.py` seulement** (`VIDEO_SOURCE`, `WEBRTC_CAMERA_*`, `WEBRTC_HW_ENCODER` — le publisher garde les siennes). **Garder `import aiohttp`** (proxy WHEP). Supprimer `webcam_track.py`, `jpeg_capture.py`, `testpattern_track.py`, `webrtc_encoder_patch.py`, `camera_devices.py`, et `list_basler_cameras()` (zéro appelant).

**Gain notable :** `aiortc` **et** `av` disparaissent complètement du projet (`requirements.txt` passe de 5 à 3 lignes). `ORIN_NANO.md` documente la compilation d'`av` depuis les sources comme le point dur de l'installation Jetson — cette douleur disparaît. À mettre en avant dans la doc, pas en note de bas de page.

**Mode « sans caméra » à restaurer.** Supprimer `/offer` retire `WEBRTC_SOURCE=testpattern`. Le `testsrc2` d'ffmpeg (`MEDIAMTX.md`) le remplace fonctionnellement mais sans horodatage pixel → télémétrie vide. **Recommandé (~15 lignes)** : ajouter `WEBRTC_CAMERA_BACKEND=testpattern` à `_open_capture()`, rendant un objet à `.read()`/`.release()` synthétique ; `draw_timestamp` s'applique alors normalement et la télémétrie fonctionne sans aucune caméra.

---

## Phase 2 — Canal de contrôle (le seul qui traverse les process : `/ws/gimbal`)

**Extraire `server_link.py`** — sortir le client WS de `TrackingLink` dans un `ServerLink` partagé (`register(role, …) -> Slot`, un seul socket, N participants). Il n'importe **ni `cv2` ni `tracker_server`**, ce qui préserve la propriété d'import différé de `mediamtx_publisher.py` pour un déploiement caméra-sans-suivi. Deux changements pendant le déplacement : `_rx` diffuse le dict complet à tous les participants (aujourd'hui il jette tout ce qui n'a pas `track_command`), et `_tx` scrute à cadence fixe (aujourd'hui il dépend de la cadence de suivi, qui n'existe plus si le suivi est coupé). Un `hello` par rôle à chaque reconnexion — et **un publisher caméra-seul ne doit PAS entrer dans `tracker_sources`**, sinon `track_engine` bascule à `"server"` sans moteur derrière.

**Nouveau `camera_link.py`** (`CameraControlLink`) : thread dédié ~10 Hz qui réconcilie **au niveau** sur `seq` et appelle `cap.apply_params(...)`. **Pas** sur la boucle vidéo (règle cardinale : elle ne doit jamais attendre — une écriture GVCP peut bloquer jusqu'au timeout de contrôle sur un paquet perdu), **pas** dans `_read_loop`.

**Protocole.** Clés **logiques** sur le fil (liste blanche ~10 clés), jamais de noms GenICam bruts : c'est ce qui rend *impossible* l'écriture de `Width` par un client bogué, qui cisaillerait le pipe définitivement.

- onglet → serveur : `{"cmd":"camera_set","params":{…}}`, `{"cmd":"camera_reset"}`
- publisher → serveur : `hello role="camera"`, puis `camera_state` = `{applied_seq, error, device{…}, nodes{clé:{available,writable,type,value,min,max,inc,unit,options,clamped,hw_max}}}`
- serveur → tous : `camera_command` **inconditionnel** (réconciliation au niveau) + `camera_link` (booléen) + `camera` **seulement quand la révision change** (le rapport fait ~1 Ko ; à 50 Hz × N onglets ce serait du gaspillage, et les onglets ne réconcilient pas). Un onglet qui arrive en cours de session reçoit un instantané juste après `gimbal_clients.add(ws)`.

**`reset` doit être un booléen explicite, pas « params vide »** : au redémarrage du serveur `camera_command` repart à `seq:0, params:{}`, et sans ce drapeau le publisher réappliquerait les défauts en silence, annulant les réglages de l'opérateur.

**Ne pas copier le chien de garde orphelin** (`TRACK_ORPHAN_S`) : juste pour une ROI, faux pour une exposition, qui doit persister et être réappliquée à la reconnexion.

`SERVER_CAMERA_CONTROL` par défaut **actif** (opt-out), et seulement si `isinstance(cap, BaslerCameraCapture)`.

---

## Phase 3 — `basler_camera.py` : capacités et écritures

**Résolveur générique** sur table `_NODES` (`exposure: ("ExposureTime","ExposureTimeAbs")`, `gain: ("Gain","GainRaw")`, …), discriminant **`IsAvailable()`**, résolu une fois puis mémorisé. Migrer `_frame_rate_node()` dessus au passage (sa correction dépend aujourd'hui de l'ordre de deux lignes).

**Unités non comparables** entre conventions : `Gain` en dB (SFNC 2.x) vs `GainRaw` en DN entiers (1.x). L'unité est **lue à l'exécution** et remontée à l'UI, jamais codée en dur côté client. Idem min/max : une ace 2 **mono** n'a pas de balance des blancs du tout → `available:false` et la section disparaît de l'UI.

**Balance des blancs = section critique.** `BalanceRatioSelector` est un état **global** du node map : un `Selector=Red; SetValue` entrelacé avec un `Selector=Blue; GetValue` écrit ou lit silencieusement le mauvais canal. Sélecteur + accès sous **un seul verrou**, en lecture comme en écriture. Ajouter `_param_lock` (distinct de `_lock`, qui ne garde que `_latest_frame`).

**Ordre d'application** par groupe : si l'auto est demandé explicitement, il gagne ; sinon, forcer `Auto=Off` **avant** toute écriture manuelle (sans quoi le nœud n'est pas inscriptible). Clamper aux **deux** bornes (`_configure` ne clampe que `.Max` aujourd'hui) puis arrondir à `.Inc` et re-clamper.

**Plafond d'exposition — trois endroits, sinon contournable :** le `max` rapporté, l'écriture elle-même, **et `AutoExposureTimeUpperLimit`**. Sans ce troisième, il suffit d'activer l'auto-exposition et d'entrer dans une pièce sombre pour que la caméra dépasse la période d'image toute seule.

`_assert_geometry_unchanged()` après chaque lot (`Width`/`Height`/`PayloadSize`) : transforme le mode de défaillance catastrophique (cisaillement permanent du flux, aucune exception levée) en erreur bruyante.

Compteur `frame_count` dans `_read_loop` → `fps_measured` réel. C'est **le** chiffre qui rend la leçon du GVSP auto-diagnostiquable (8000 vs 1440 → 11 vs 30 fps, cf. commentaire de `_configure`) ; le fps client ne peut pas le montrer, il compte les doublons (~48).

Corriger aussi, tant qu'on y est : `GevSCPSPacketSize.GetValue()` n'est pas gardé et lève sur un transport non-GigE ; et le docstring du module prétend encore que la classe n'est branchée à aucun pipeline vidéo.

---

## Phase 4 — Le panneau

Nouveau hook `useCameraLink.ts` (sa propre connexion `/ws/gimbal` — `useGimbalLink` n'a qu'un appelant et ses options sont calculées dans la partie la plus subtile de `TargetingHud` ; un second client est gratuit côté serveur, l'état gimbal étant entièrement diffusé). **Il n'envoie pas de `hello`** : `role:"camera"` est réservé au publisher, sinon le panneau prétendrait qu'une caméra est présente.

`CameraPanel.tsx` réécrit, sans props, entièrement piloté par le rapport de capacités :

| Section | Contenu |
|---|---|
| **EXPOSITION** | Off / Une fois / Continu · curseur temps d'expo (bornes lues sur la caméra) · limite auto + cible auto quand auto ≠ Off · case « étendre au-delà de la cadence » si `clamped` |
| **GAIN** | Même bascule · curseur avec l'**unité rapportée** (dB ou DN) |
| **BALANCE DES BLANCS** | Rendue seulement si `wb_auto.available` · bascule + R/V/B |
| **CAPTEUR** (lecture seule) | Modèle · série · résolution · **cadence demandée / possible / mesurée** · **paquets GVSP** · température |

C'est le bloc **CAPTEUR** qui remplace vraiment le sélecteur de caméra. La ligne GVSP mérite sa place : afficher un avertissement quand `fps_measured < 0,9 × fps_resulting` (« vérifier la taille de paquet / le MTU de l'interface ») rend le piège 8000-vs-1440 auto-diagnostiquable, au lieu d'exiger qu'on relise le code.

**Curseur vs télémétrie** : le rapport arrive à ≤2 Hz ; un curseur qui saute en cours de glissement est inutilisable. Règle : tant qu'une clé est *en attente*, afficher la valeur locale ; libérer à la réception d'une valeur concordante, ou après 2 s — et alors la valeur rapportée gagne, ce qui est correct : ça signifie que la caméra a clampé ou refusé.

`SliderRow` est déjà dupliqué à l'identique dans `LaserPanel` et `SettingsPanel` — troisième copie : l'extraire en composant partagé (et le guide de design démontrera celui-là).

**Piège de mise en page** : `FloatingPanel` n'a pas de hauteur par défaut et `useDraggablePanel` utilise `STACK_SLOT_HEIGHT = 230` avec un calcul ancré en bas ; un panneau de ~600 px chevauchera la Télémétrie au premier rendu. Ajouter un `defaultHeight` (le stockage existant reste compatible : `JSON.stringify` omet un `height` indéfini, donc les positions déjà mémorisées survivent).

---

## Documentation (obligatoire dans le même lot, cf. `frontend/CLAUDE.md`)

`ROADMAP.md` : corriger la ligne « Exposer les vrais réglages caméra » (« via `/ws/gimbal`, **pas** l'API HTTP — la caméra est dans un autre process »), retirer « en conservant le changement de caméra à chaud » de la suivante (le hot-swap est supprimé volontairement), mettre à jour l'état actuel (3 transports → 1, chute des dépendances), rescoper « Multi-caméra robuste » vers la sélection par numéro de série Basler, et **ajouter le ticket séparé** `-use_wallclock_as_timestamps` avec une mesure de latence avant/après comme critère d'acceptation.

`README.md` / `ORIN_NANO.md` : tables de variables d'environnement, disparition d'aiortc/av (**mettre en avant l'installation Jetson simplifiée**), nouvelle section « Réglages caméra » (SFNC 2.x vs 1.x, règle exposition↔cadence, diagnostic GVSP), et la note d'ordre « reconstruire `dist/` avant de relancer `server.py` » — sinon l'ancien bundle appelle un `/offer` qui n'existe plus.

Guide de design : `Anatomy.tsx` (ligne CAMÉRA), `InterfaceMockup.tsx` (stub 150×52 → ~150×130, re-caler les stubs voisins et les ancres de légende), `States.tsx` (« transport ≠ MediaMTX » n'existe plus ; nouveaux états vides « aucune caméra pilotable » / « publisher déconnecté »), `Components.tsx` (import relogé).

---

## Vérification

1. **Suppression** : `npm run build` (deux entrées) + `npm run lint` ; puis `python -c "import server, mediamtx_publisher"` dans un venv où **`aiortc` et `av` sont désinstallés**. Vider `__pycache__` — un `.pyc` périmé masque un import oublié.
2. **Non-régression suivi** : les 22 tests existants (`t_server`, `t_legacy`, `t_link`) + le cycle désigner → arrêter → redésigner.
3. **Caméra, sur la acA1300** : lire le rapport de capacités (doit résoudre `ExposureTimeAbs`/`GainRaw` — le chemin SFNC 1.x, celui qui pourrirait sans test) ; faire varier exposition et gain et **vérifier visuellement l'image** ; vérifier que le curseur est grisé quand l'auto est en Continu ; vérifier que le plafond tient **y compris via l'auto** (activer l'auto dans le noir : `AutoExposureTimeUpperLimit` doit rester sous la période d'image).
4. **Cadence** : `fps_measured` doit rester ≈ `fps_resulting` pendant toute la manipulation, et le `fps=` d'ffmpeg ne doit pas bouger.
5. **Cycle de vie** : tuer le publisher → contrôles grisés (`camera_link` faux), commande conservée ; le relancer → réglages réappliqués automatiquement. Redémarrer `server.py` → **les réglages ne doivent PAS revenir aux défauts** (c'est le test du drapeau `reset` explicite).
6. **Multi-onglets** : deux onglets voient le même état ; un onglet ouvert en cours de session reçoit l'instantané.
7. **Persistance** : redémarrage complet de la carte → les derniers réglages sont réappliqués.
