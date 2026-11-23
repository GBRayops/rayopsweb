# RAYOPS — Roadmap : du PoC au produit

Chemin du PoC actuel vers le produit réel, en épics → stories, prêt à
reporter dans Jira. Voir aussi `jira-import.csv` (import en masse) et le
tableau Kanban web.

## État actuel

Chaîne **vidéo réelle** : capture caméra (USB/V4L2, Basler GigE Vision, ToF, ou
mire synthétique) → relais **MediaMTX/WHEP**, télémétrie. **Un seul transport**
depuis la suppression de `/offer` (aiortc) et `/ws/video` (JPEG) : tous deux
passaient par OpenCV/V4L2, donc étaient incapables de voir une caméra GigE
Vision — ils étaient déjà morts sur le montage réel. Conséquence notable :
`aiortc` **et** `av` ont disparu des dépendances (`requirements.txt` : 5 → 3
lignes), ce qui supprime la compilation de PyAV depuis les sources, jusqu'ici le
point dur de l'installation Jetson.

Les **réglages caméra sont réels** (exposition, gain, balance des blancs, plus un
bloc capteur en lecture), pilotés via `/ws/gimbal` et mémorisés sur la carte. Le
**suivi de cible est réel** (fil ou objet), calculé dans le **pipeline de
capture** en amont de l'encodage (`SERVER_TRACKING=1`) — donc indépendant du
navigateur — avec repli sur le moteur du navigateur si le suivi serveur est
absent. Reste **simulé** : laser, gimbal (simulé côté serveur, avec seam vers un
vrai driver), profondeur/nuage de points, reconnaissance IA,
angles/coordonnées/distance.

## Légende

- **Label** : `[FE]` frontend · `[BE]` backend · `[FE+BE]` les deux · `[Doc]`.
- **Priorité** : `P0` chemin critique · `P1` important · `P2` souhaitable ·
  `P3` plus tard.
- **Estimation** : `S` ≤ 2 j · `M` ~1 sem · `L` ≥ 2 sem.

Format d'une story : **Titre** `[Label · Prio · Est]` — description.

---

## ✅ Done (contexte — déjà livré)

- `[BE]` Serveur aiohttp : `/time`, proxy WHEP origine unique, `/ws/gimbal`, service statique du frontend.
- `[BE+FE]` Relais MediaMTX (WHEP) « encoder une fois, diffuser à N » + publisher (overlay horodatage) — **transport unique**.
- `[BE]` Capture caméra : USB (OpenCV/V4L2), Basler GigE Vision (pypylon), ToF blaze, mire synthétique.
- `[BE+FE]` **Réel** : réglages caméra (exposition/gain/balance des blancs + identité/santé du capteur) pilotés par clés logiques sur `/ws/gimbal`, résolveur SFNC 1.x/2.x, plafond exposition↔cadence, persistance sur la carte.
- `[FE]` Console HUD plein écran (React 19 + MUI).
- `[BE]` **Retiré volontairement** : `/offer` (aiortc), `/ws/video` (JPEG), `/cameras`, `POST /camera` (hot-swap V4L2), et le sélecteur de transport — chemins morts sur le matériel réel. Voir `PANNEAU_CAMERA.md`.
- `[FE+BE]` Télémétrie : FPS, latence (horodatage en pixels), débit/jitter/pertes (`getStats`), décalage d'horloge (`/time`).
- `[FE]` Ciblage simulé : réticule cur/set, zoom/pan, modes manuel/tracé/mesure/zone ; altimètre PROFONDEUR + croix de visée.
- `[FE]` Simulé : nuage de points (fakeDepth) + mini-carte + inspecteur ; reconnaissance IA ; panneaux Réglages & Laser.
- `[FE+BE]` **Réel** : suivi de cible (fil + objet) — calculé dans le pipeline de capture (`tracker_server.py`/`tracking_link.py`, indépendant du navigateur), moteur frontend conservé en **repli** ; gimbal simulé côté serveur (boucle position à vitesse finie, consigne dérivée du suivi, seam vers vrai driver).
- `[FE]` Guide de design vivant (styleguide imprimable/PDF).

---

## ÉPIC 1 — Portage carte embarquée & performance

- **Porter la pile sur la carte embarquée cible** `[BE · P0 · M]` — Installer et valider le serveur Python (aiohttp) et le build frontend sur la carte cible ; confirmer le démarrage, l'accès LAN et le flux vidéo bout-en-bout, en repartant des procédures de déploiement existantes.
- **Pipeline d'encodage vidéo matériel (GStreamer)** `[BE · P0 · L]` — Remplacer l'encodage H.264 logiciel (x264), aujourd'hui goulot CPU et cause de plantages sous charge, par l'encodeur matériel de la carte via un pipeline GStreamer ; débloque la montée en résolution/fps.
- **Corriger la base de temps média du publisher (`-use_wallclock_as_timestamps`)** `[BE · P1 · S]` — **Défaut préexistant, sans rapport avec la caméra** : `mediamtx_publisher.py` annonce `-framerate 30` à ffmpeg alors qu'il lui pousse ~48 frames/s (la boucle rend la dernière frame captée, elle n'est pas cadencée par la caméra). Le temps média court donc ~1,6× plus vite que l'horloge murale. Le chemin `nvv4l2` passe déjà `-use_wallclock_as_timestamps 1` ; les autres non. **Critère d'acceptation : une mesure de latence bout-en-bout avant/après** (horodatage pixels, panneau Télémétrie), pour prouver le sens de l'effet. À traiter SEUL, jamais mêlé à un autre changement du chemin vidéo — sinon toute régression de latence devient inattribuable.
- **Brancher l'encodage matériel sur MediaMTX** `[BE · P0 · M]` — Publier le flux encodé matériellement vers MediaMTX (au lieu du publisher ffmpeg logiciel actuel), pour garder le patron « encoder une fois, diffuser à N » sans coût CPU par spectateur.
- **Banc de performance** `[BE · P1 · M]` — Mesurer résolution/fps max stable, charge CPU, latence bout-en-bout et budget d'alimentation ; documenter les limites sûres pour éviter les plantages observés en encodage logiciel.
- **Démarrage automatique au boot** `[BE · P1 · S]` — Mettre serveur + MediaMTX + publisher en service géré (démarrage auto, redémarrage), à la place du lancement manuel actuel.
- **Journalisation persistante + supervision** `[BE · P2 · M]` — Logs persistants (qui survivent au reboot) et supervision qui relance les process en cas de crash, pour un fonctionnement sans opérateur.

## ÉPIC 2 — Caméra RGB industrielle

- **Capture caméra industrielle (GenICam / GigE-USB3 Vision)** `[BE · P0 · L]` — Intégrer l'acquisition depuis une caméra industrielle via une interface standard, en remplacement de la webcam USB pilotée par OpenCV.
- **Abstraction « source vidéo »** `[BE · P1 · M]` — Définir une interface commune de source (pilote caméra réel, mire de test conservée) pour découpler la capture du reste du pipeline et faciliter le changement de matériel.
- **✅ Exposer les vrais réglages caméra (fait)** `[BE · P1 · M]` — Exposition, gain, balance des blancs, identité/santé du capteur remontés via **`/ws/gimbal`**, **pas** l'API HTTP : la caméra est dans un AUTRE process (`mediamtx_publisher.py`) et `server.py` n'y a aucun accès. Clés logiques en liste blanche, bornes/unités/inscriptibilité lues sur le matériel (résolveur SFNC 1.x/2.x sur `IsAvailable()`), réglages mémorisés sur la carte. Voir `camera_link.py`, `server_link.py`, `basler_camera.py`.
- **✅ Panneau Caméra réel (fait)** `[FE · P1 · M]` — Panneau sans props, entièrement piloté par le rapport de capacités : sections Exposition / Gain / Balance des blancs / Capteur, curseurs bornés et unités affichées telles que rapportées, section masquée quand le réglage n'existe pas (capteur mono). Le hot-swap de caméra n'est PAS conservé : il a été supprimé volontairement (il ne fonctionnait que sur `/dev/videoN`).
- **Réglage de la cadence depuis l'UI** `[FE+BE · P2 · S]` — Volontairement HORS du lot précédent : la cadence est annoncée à ffmpeg au lancement (`-framerate`), donc la changer à chaud demande de gérer le redémarrage du pipeline d'encodage. À traiter avec le ticket `-use_wallclock_as_timestamps` de l'Épic 1.
- **Multi-caméra robuste** `[BE · P2 · S]` — Sélection par **numéro de série Basler** (`WEBRTC_BASLER_SERIAL`, déjà en place) : la fiabiliser pour plusieurs capteurs GigE sur le même réseau — énumération, reconnexion après coupure, une instance de publisher par capteur (RTSP/log distincts). Plus de hot-swap `/dev/videoN` : hors sujet sur GigE Vision.

## ÉPIC 3 — Profondeur / ToF (nuage de points réel)

- **✅ Acquisition ToF + nuage réel (fait)** `[BE · P0 · L]` — Basler blaze-101 (640×480 @ 20 Hz) via `blaze_camera.py`, détenue par `depth_publisher.py`. Le composant `Range` est lu en `Mono16` et exposé BRUT par `read_range()`, avec les intrinsèques lues sur la caméra (`Scan3dFocalLength`, `Scan3dPrincipalPoint*`). **Attention** : ces valeurs ne sont PAS des millimètres mais des unités à l'échelle `Scan3dCoordinateScale` (0,15259), et `Range` est déjà la profondeur sur l'axe optique — établi par comparaison pixel à pixel avec `Coord3D_ABC32f`, pas depuis la doc. Voir la docstring de `blaze_camera.py`.
- **✅ Protocole d'envoi profondeur/nuage (fait)** `[BE · P0 · M]` — Canal binaire dédié `/ws/depth` (**pas** MediaMTX : il ne transporte que des codecs vidéo, et H.264 détruirait les millimètres ; **pas** `/ws/gimbal` non plus : sa diffusion séquentielle à 50 Hz porte la boucle de suivi, qu'une frame de 38 ko retarderait). En-tête de 56 octets + charge uint16, intrinsèques dans chaque frame, densité commutable en direct (44×26 / 160×120 / 640×480), émission coupée quand personne ne regarde. Voir `depth_link.py` et son miroir `frontend/src/lib/depthFrame.ts`.
- **✅ Remplacer fakeDepth côté frontend (fait)** `[FE · P0 · M]` — Scène 3D, mini-carte, règle de profondeur et barre de statut alimentées par le flux réel via `useDepthLink`/`DepthLinkContext`. `fakeDepth` devient le chemin de REPLI (aucune source branchée), signalé comme tel dans l'UI. Les mesures invalides sont compactées hors du rendu plutôt que dessinées à l'origine caméra.
- ~~**Calibration RGB ↔ profondeur**~~ `[FE+BE · P1 · L]` — **Fait.** Extrinsèque stéréo mesurée, transportée dans le bloc `fusion` de `/ws/depth`, et consommée par le panneau `FUSION RGB↔ToF`. Voir `CALIBRATION.md`. ⚠️ La transformation est frontend, mais ce n'est **pas** « purement frontend » comme annoncé ici auparavant : l'artefact, la résolution d'étalonnage qui le rend interprétable, la validation de série et le rechargement à chaud sont des devoirs **backend**.
- **Assistant d'étalonnage** `[FE+BE · P2 · L]` — Étalonner depuis l'interface, sans ligne de commande ni copie manuelle de fichiers. Exige l'intensité de la blaze pendant la session (une mire plane n'a aucun contraste de PROFONDEUR : elle est indétectable dans `Range`), une socket dédiée pour les images pleine trame, et le solveur en sous-process. Détail en Phase 2 de `CALIBRATION.md`.
- **Améliorer la couverture d'étalonnage** `[· P1 · S]` — Défaut **chiffré**, pas une intuition : couverture radiale 55,9 % pour une cible de 60 %, **1 cellule visitée sur 9**, étendue d'échelle 1,97× pour une cible de 2,5×. Le modèle de distorsion est donc extrapolé sur les 44 % externes du rayon, et la fusion dérive visiblement en bord de champ. Une nouvelle campagne de prises, mire portée jusqu'aux bords du cadre, corrige ça sans une ligne de code.
- **✅ Distance réelle au point cliqué (fait)** `[FE · P1 · M]` — Déprojection pinhole avec les vraies focales (`unprojectCell`), colormap pilotée par les bornes `near_mm`/`far_mm` de la caméra (0–10 m) au lieu des 0,4–2,5 m simulés. Un point sans retour valide n'est pas sélectionnable, et le boresight affiche `--.-- M` plutôt que `0.00`.
- **✅ Réglages du capteur ToF (fait)** `[FE+BE · P1 · M]` — Mode, exposition, seuil de confiance, portée et les quatre filtres de post-traitement, exposés par `/ws/depth` (`depth_camera_set` / `depth_camera_report`) et pilotés depuis le panneau « CAPTEUR ToF ». Bornes et choix LUS sur le capteur, valeurs bridées au pas d'incrément réel. Mesuré : l'exposition et les filtres font passer la couverture de 34 % à 67 % des pixels ; le mode et le seuil de confiance, eux, ne changent rien.
- **Composant `Confidence`** `[BE · P2 · S]` — Toujours désactivé à la source. Permettrait de pondérer/écarter les points douteux (« flying pixels » aux bords d'objets) au lieu du seul test `brut == 0`, et de diagnostiquer les zones vides. Un plan GigE de plus, un bit de `flags`.
- **Aide au réglage de lentille** `[BE · P2 · M]` — Visualiser la profondeur de champ pour aider à régler la lentille selon la taille de faisceau/spot visée.

## ÉPIC 4 — Gimbal réel (pilotage + calibration)

- **✅ Boucle gimbal simulée côté serveur (fait)** `[BE+FE · P1 · M]` — Le serveur simule le gimbal (`/ws/gimbal`, server.py) : il reçoit la cible de l'opérateur, fait glisser une position az/élévation à **vitesse angulaire finie** (« comme le vrai ») et la renvoie ~50×/s ; le frontend en pilote le réticule « position actuelle » (`cur`) pour toute visée, avec repli local si le lien tombe. Seams prêts : `target_to_gimbal_setpoint` / `gimbal_position_to_target`.
- **Pilote/commande du gimbal** `[BE · P0 · L]` — Remplacer le simulateur par la communication avec le gimbal réel (série/CAN/réseau selon le matériel) : envoi de consignes et lecture d'état, branchés sur les seams existants (`target_to_gimbal_setpoint`) — la boucle fermée UI ↔ position est déjà en place, simulée.
- **Calibration parallaxe gimbal ↔ caméra** `[FE+BE · P1 · L]` — Calculer la transformation réelle compensant le décalage de montage (gimbal déporté/plus haut que la caméra) — ce que le panneau Réglages préfigure.
- **Panneau Réglages réel** `[FE · P1 · M]` — Brancher les curseurs offset/déport sur cette vraie calibration.
- **Sécurité mouvement** `[BE · P1 · M]` — Gérer butées/limites d'angle, recentrage/home, vitesses et accélérations sûres.
- **Manette → gimbal réel** `[BE · P2 · M]` — Faire piloter le gimbal réel par la manette (aujourd'hui la manette ne bouge qu'un réticule simulé).

## ÉPIC 5 — Laser réel (armement / tir / sécurité)

- **Interface de commande laser** `[BE · P0 · L]` — Piloter le laser réel via son interface matérielle : armement, tir, puissance, cadence, durée de pulse.
- **Chaîne de sécurité** `[BE · P0 · L]` — Interlocks, arrêt d'urgence, conditions d'armement et délais — prérequis critique avant tout tir réel.
- **Panneau Laser réel** `[FE · P0 · M]` — Brancher le panneau Laser sur la vraie commande (remplace l'état purement visuel/simulé actuel).
- **Rétroaction d'état réelle** `[FE · P1 · S]` — Piloter le bandeau « TIR EN COURS » et le liséré rouge par l'état matériel réel (armé/tir), pas par une simulation.
- **Journalisation/audit des tirs** `[BE · P2 · S]` — Tracer chaque tir (horodatage, paramètres) pour l'audit et la sécurité.

## ÉPIC 6 — Reconnaissance IA & suivi réels

- **Pipeline d'inférence** `[BE · P0 · L]` — Faire tourner un modèle de détection d'objets sur le flux vidéo (choix du modèle, prétraitement, cadence).
- **Diffusion des détections** `[BE · P0 · M]` — Transmettre boîtes/classes/scores au frontend (format, cadence), synchronisés avec l'image.
- **Remplacer fakeDetections** `[FE · P0 · M]` — Alimenter la surcouche `AiDetectionOverlay` avec les vraies détections.
- **✅ Suivi réel fil + objet (fait)** `[FE · P1 · M]` — Suivi **côté frontend**, sur la vidéo WebRTC affichée (faible latence, synchro image ; lecture pixels par frame). Deux moteurs au choix : **Fil** (scan d'arêtes perpendiculaire + PCA) et **Objet** (Lucas-Kanade / Median-Flow : coins Shi-Tomasi, contrôle forward-backward, translation/échelle médianes, re-semis). La ROI n'amorce que le départ : le suivi continue sur toute l'image (hors ROI) et se ré-accroche après perte. Désignation par ROI, réticule accroché (ligne ou boîte) ; panneau « Suivi » (Fil/Objet, verrouillé/perdu, réactivité, score/angle). Voir `useTracker.ts`, `lib/trackers/`, `coverTransform.ts`.
- **✅ Moteurs de suivi OpenCV côté serveur (`tracker_server.py`) (fait)** `[BE · P2 · M]` — Port de `lineTracker.ts`/`flowTracker.ts` en OpenCV vectorisé (`Sobel ksize=1`, bit-pour-bit identique à la différence centrale du TS, pour le Fil ; `goodFeaturesToTrack` + `calcOpticalFlowPyrLK` pour l'Objet), même interface `init`/`update`, mêmes constantes et même `PROC_W = 480` qu'en TS — code miroir, diffable. Banc d'essai autonome (`python -m tracking.tracker_server --mode …`).
- **✅ Thread de suivi dans le publisher (`tracking_link.py`) (fait)** `[BE · P2 · M]` — Suivi sur la frame brute PRÉ-encodage, dans un thread séparé alimenté par un « dernier cadre » partagé (remplace, ne file pas — même patron que `basler_camera.py`) : la boucle capture → ffmpeg n'attend jamais. Cadence bornée à `MEDIAMTX_TRACK_HZ` (20 Hz par défaut) côté producteur, donc zéro copie tant qu'aucune ROI n'est désignée. Client WebSocket vers `/ws/gimbal` avec reconnexion. Activé par `SERVER_TRACKING=1`, désactivé par défaut.
- **✅ Commandes `start_track`/`stop_track` sur `/ws/gimbal` (fait)** `[BE · P2 · S]` — Les deux commandes (mode, ROI vidéo-normalisée, axes, base), un état `track_command` rediffusé dans le message périodique (même patron que `track_state`, réconciliation au niveau via `seq`), et un champ `track_engine` qui annonce en continu si un moteur de suivi serveur est vivant.
- **✅ Boucle gimbal fermée côté serveur (fait)** `[BE · P2 · M]` — Quand le suivi serveur est actif, `set_az`/`set_el` sont dérivés directement de `track_state.point` (filtre d'axes porté du frontend) : la poursuite continue sans aucun navigateur connecté. `cmd:"set"` est ignoré pendant le suivi (sinon l'écho de l'onglet et le suivi se battent à 50 Hz). Deux chiens de garde : source muette → « perdu », commande orpheline → relâchée.
- **✅ Bascule serveur/local côté frontend (fait)** `[FE · P2 · M]` — `TargetingHud` envoie la ROI (`start_track`) au lieu de démarrer le moteur local, `useTracker` reste complètement au repos (canvas non alloué), et le suivi reçu s'affiche par le chemin de rendu distant déjà en place. Repli automatique sur le moteur local si aucun suivi serveur n'est annoncé ou si le transport n'est pas MediaMTX ; indicateur de moteur dans le panneau « Suivi ».
- **Vérification d'indépendance au navigateur** `[Doc · P2 · S]` — Procédure reproductible : désigner une cible, mettre l'onglet en arrière-plan, le fermer, tuer le navigateur — le gimbal doit continuer de suivre. Plus : non-régression du chemin vidéo (fps ffmpeg, intervalle d'écriture), charge CPU (`tegrastats`), cohérence multi-onglets. À consigner dans `ORIN_NANO.md`.
- **Réglage du moteur Fil sur images réelles** `[BE · P1 · S]` — `EDGE_MIN`, `MIN_INLIERS`, `SPREAD_REF`, `EMA_A`, `EMA_END`, `SCORE_LOST` n'avaient JAMAIS été exercés : le scan perpendiculaire de `lineTracker.ts` indexait un `Uint8Array` avec des coordonnées fractionnaires (→ `NaN`), donc la branche inlier était morte et le mode Fil ne verrouillait jamais (le gimbal ne suivait pas un fil, malgré une superposition qui semblait fonctionner). Corrigé (`Math.round`) des deux côtés ; reste à régler ces constantes sur de vraies prises de vue.
- **Tracker d'objets compacts (small-AI)** `[BE · P2 · M]` — Pour des cibles difficiles : `TrackerNano`/`TrackerVit` (déjà dans OpenCV, modèles ONNX à ajouter) ou KCF/CSRT (opencv-contrib).
- **Prédiction (lead)** `[FE+BE · P2 · M]` — Estimer la vitesse de l'objet pour viser en avance (réintroduit l'option « prédiction » du panneau, retirée en v1).
- **Optimiser l'inférence embarquée** `[BE · P1 · M]` — Accélérer le modèle sur la carte (accélérateur matériel/quantization) pour tenir la cadence temps réel.

## ÉPIC 7 — Ciblage & données réelles

- **Vraies données de ciblage** `[BE · P1 · M]` — Calculer coordonnées, azimut, élévation et distance réels (remplace les valeurs simulées de la barre d'état).
- **Barre d'état réelle** `[FE · P1 · S]` — Afficher ces vraies données dans la barre d'état supérieure.
- **Conversion pixel → angle** `[FE+BE · P2 · M]` — Convertir une position pixel en angle réel via un FOV calibré, base d'une visée précise.

## ÉPIC 8 — Durcissement produit & infra

- **Durcir le proxy MediaMTX** `[BE · P1 · M]` — Auth, CORS, ports maîtrisés et fermeture propre des sessions WHEP côté proxy origine unique.
- **Sécurité réseau** `[BE · P1 · M]` — TLS si le flux sort du LAN, contrôle d'accès à la console.
- **Tests + CI** `[FE+BE · P1 · M]` — Tests unitaires/e2e frontend et tests backend, automatisés en intégration continue (build + lint déjà en place).
- **Config centralisée** `[BE · P2 · S]` — Regrouper les variables d'environnement dispersées dans un fichier de configuration unique.
- **Robustesse reconnexion** `[FE+BE · P2 · M]` — Gérer proprement reconnexions, multi-spectateurs et erreurs (pertes de flux, sessions WHEP).
- **Perf du bundle & accessibilité** `[FE · P3 · S]` — Réduire la taille du bundle (code-splitting) et améliorer l'accessibilité.
- **Docs à jour** `[Doc · P2 · S]` — Maintenir le styleguide vivant et les docs de déploiement à chaque nouvelle feature (règle déjà établie).

---

## Découpage en sprints (indicatif)

1. **Fondations matérielles** : Épic 1 + Épic 2 — débloque une vraie image performante.
2. **Perception** : Épic 3 (ToF) + Épic 6 (IA/suivi).
3. **Actionnement** : Épic 4 (gimbal) + Épic 5 (laser) + Épic 7 (données réelles).
4. **Durcissement** : Épic 8 en continu, renforcé en fin de parcours.
