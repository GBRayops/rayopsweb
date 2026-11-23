# Fusion RGB ↔ profondeur — étalonnage, protocole, rejeu

> **État : Phase 1 et Phase 2 livrées (backend, frontend, assistant).**
>
> Reste la **validation sur matériel** — voir §1 et §6.3.
>
> Backend : `fusion_calibration.py` (chargeur), bloc `fusion` sur `/ws/depth` dans
> `server.py`, `depth_replay.py` (rejeu sans caméra), `plane_depth.py` +
> `verify_fusion.py` (validation numérique), `annotate_calibration.py`,
> `test_fusion_calibration.py` (40 tests). Enrichissements de
> `calibration.py` / `capture_images.py` / `basler_camera.py`.
>
> Frontend (étapes F et G) : `frontend/src/lib/fusionCalibration.ts` (module pur —
> types du fil, parsing défensif, projection, frustum décentré), son test vitest
> contre `cv2.projectPoints` sur 1024 points, `export_projection_fixture.py` qui
> produit la fixture, `useVideoSize` / `useFusionState` / `FusionContext`,
> le recalage dans `PointCloudScene` + `PointCloudOverlay3D`, la colorisation GPU,
> le panneau `FusionPanel`, le rejeu navigateur (`useReplayVideoStream`), et les
> répercussions dans `src/styleguide/`.
>
> Enregistrement et rejeu réels : voir `ENREGISTREMENT.md` — et §5.1 ci-dessous
> pour ce que chacun des trois rejeux prouve, puisqu'ils ne se remplacent pas.
>
> Phase 2 (assistant) : `calib_detect.py`, `calib_coverage.py` (jumeau stdlib),
> `calib_solver.py` (sous-process + déploiement atomique), `calib_link.py`,
> `calib_replay.py`, le bloc `/ws/calib` de `server.py`, le câblage des deux
> publishers, `blaze_camera.enter/exit_calibration_mode()` + `read_intensity()`,
> et côté frontend `lib/calibState.ts`, `hooks/useCalibLink.ts`,
> `components/CalibrationWizard.tsx`. 46 tests dans `test_calib.py`, 25 en vitest.
>
> **Reste à faire** : l'amélioration de la couverture d'étalonnage (§2) — que
> l'assistant rend maintenant faisable —, la validation de l'étape H sur la
> blaze (§6.3), et la validation VISUELLE sur la Jetson : le seul critère
> d'acceptation véritable, qui exige la carte et les deux caméras.

## Corrections apportées à ce document pendant l'implémentation

Trois points de ce document se sont révélés incomplets à l'écriture du frontend.
Ils sont corrigés dans le code, et signalés ici pour que la prochaine lecture ne
reparte pas de l'énoncé initial.

1. **Le rognage `object-fit: cover` est un facteur de la matrice de projection**,
   et n'apparaissait nulle part. La vidéo remplit le stage puis est **rognée** :
   sur un écran 16:9 avec un flux 5:4, seule une bande centrale de ~72 % de la
   hauteur est visible. Le frustum doit donc être bâti sur le sous-rectangle
   visible, pas sur le seul décentrage `cx − W/2`. C'est une **deuxième** raison
   d'exiger le `useLayoutEffect` de l'étape F, indépendante du redimensionnement.
2. **`projectionMatrixInverse` doit être écrite explicitement.**
   `Raycaster.setFromCamera` passe par `Vector3.unproject`, qui lit
   `projectionMatrixInverse` — **pas** `projectionMatrix`. Ne poser que la
   seconde donne un rendu correctement recalé et des **clics qui visent l'ancien
   frustum**, sans aucune erreur. C'est la promesse « raycasting exact au pixel »
   de l'étape F, et elle est fausse sans cette ligne.
3. **La formulation « multiplier x et y par le facteur » (§6/F) est incomplète.**
   Brown-Conrady n'est multiplicatif que pour la partie **radiale** ; `p1`/`p2`
   sont **additifs**. La forme générale qui conserve la propriété voulue est
   `X' = x_d·Z`, `Y' = y_d·Z`, `Z` conservé, où `x_d, y_d` sont les normalisées
   distordues complètes. Sur cet artefact `p1 = p2 = 0`, donc les deux
   coïncident — un test de mutation le confirme : supprimer les termes
   tangentiels ne fait échouer aucun test aujourd'hui. Elles divergeront au
   premier ré-étalonnage qui les libère, d'où la forme générale dès maintenant.

Complète `ROADMAP.md` (Épic 3, ligne « Calibration RGB ↔ profondeur »). Le commit
`1e4be47` a livré l'artefact d'étalonnage et les scripts Basler ; ce document
explique comment il est **consommé** par la pile RayOps, ce que la mesure a
établi sur sa qualité, et comment reprendre le travail sur la Jetson.

---

## 1. Reprendre sur la Jetson — la liste, dans l'ordre

C'est la raison d'être de cette section : **tout le reste a été vérifié sur PC
sans matériel**. Voici uniquement ce qui exige la carte et les caméras.

### 1.1 La question bloquante : la résolution réellement diffusée

**Ce que ça décide** : si les intrinsèques d'étalonnage doivent être remises à
l'échelle, ou pas du tout.

L'étalonnage a été fait sur des images **1280×1024** (lu dans les en-têtes PNG,
et désormais inscrit dans l'artefact). D'après la lecture du code, le flux en
direct sort à la même résolution — donc facteur d'échelle **1** — parce que
`basler_camera.py` **n'écrit jamais** `Width`/`Height` (aucun `SetValue` dans le
fichier) : `_read_geometry` ne fait que *lire*, et `WEBRTC_CAMERA_WIDTH=1920` est
par conséquent **inopérant**. `_common_args` de `mediamtx_publisher.py` n'a par
ailleurs aucun `-vf scale`.

**À vérifier** : ouvrir le panneau CAMÉRA et lire `width`/`height`.

- **1280×1024** → rien à faire, l'hypothèse tient.
- **autre chose** → les intrinsèques doivent être transformées. La formule est un
  **recadrage puis une échelle**, jamais une échelle seule :
  `cx' = (cx − offsetX) · s`, `fx' = fx · s`, avec `s = largeurFlux / largeurÉtalonnage`.
  Les nouveaux champs `offset_x`/`offset_y`/`sensor_width`/`sensor_height` du
  rapport caméra existent précisément pour ça. Si les offsets sont inconnus, le
  frontend doit **refuser de projeter** plutôt que de deviner.

### 1.2 Vérifier que le bloc `fusion` voit la vraie caméra

Avec les publishers en marche, la clé `fusion.stream` (nulle sur PC, faute de
publisher couleur) doit se remplir, et il faut vérifier qu'aucun de ces deux
avertissements n'apparaît :

- `size_mismatch` — la résolution du flux diffère de celle de l'étalonnage (§1.1) ;
- `color_serial_mismatch` — **attendu comme possible**, et volontairement un
  avertissement et non un refus : le nom de fichier de l'artefact encode le
  `DeviceID` (`22474043`) alors que `_describe_device` rapporte le
  `DeviceSerialNumber`. Sur les GigE Basler les deux coïncident habituellement,
  mais ce n'est pas garanti. **Point à confirmer sur le matériel** : si le
  `DeviceSerialNumber` de la acA1300 ne vaut pas `22474043`, l'assistant de la
  Phase 2 devra enregistrer les deux identifiants pour supprimer la déduction.

Vérifier aussi qu'aucun `blaze_intrinsics_mismatch` ne sort : les intrinsèques
annoncées par `depth_publisher.py` doivent correspondre à celles étalonnées
(fx = 513,148071 ; cx = 343,154602 ; cy = 229,769165) à 0,5 px près. Un écart
signifie un changement de binning ou de ROI sur la blaze, ce qui **invalide
l'extrinsèque**.

### 1.3 L'exclusion GigE, à ne pas oublier

Les caméras GigE Vision s'ouvrent en accès **exclusif**. Donc :

- `depth_replay.py` et `depth_publisher.py` sont **mutuellement exclusifs** (même
  emplacement de source côté serveur) ;
- `fusion.py` (l'échantillon Open3D) ne peut **pas** tourner pendant que les
  publishers détiennent les caméras ;
- `WEBRTC_CAMERA_BACKEND=blaze` sur `mediamtx_publisher.py` est incompatible avec
  `depth_publisher.py`, et rendra l'assistant de la Phase 2 impossible.

### 1.4 Non vérifiable sans matériel — la liste honnête

À valider le jour où la carte est disponible, et à ne pas supposer d'ici là :

1. `pylon.ComponentType_Intensity` et la coexistence effective `Range` +
   `Intensity` sur **cette** blaze-101 et ce firmware — plus les fps et la bande
   passante qui en résultent (`Intensity` en `Mono16` 640×480 à 20 Hz =
   **+98 Mbit/s**, et ce dépôt a déjà documenté un capteur tombé à 11 fps par
   fragmentation de paquets). C'est la seule étape de la Phase 2 qui exige le
   matériel.
2. L'inscriptibilité de `ComponentEnable` / `PixelFormat` / `GammaCorrection`
   pendant l'acquisition, et la durée réelle de la coupure du flux de profondeur
   à l'entrée/sortie du mode étalonnage.
3. La dérive de synchronisation entre les deux captures libres (aucun trigger
   commun entre les deux process — voir §6.2).
4. Le désaccord temporel couleur/profondeur et le bavement d'occlusion aux
   silhouettes : exigent une scène en mouvement et deux capteurs vivants.
5. **L'alignement visuel bout-en-bout** — le seul critère d'acceptation véritable.

---

## 2. Ce que la mesure a établi sur l'artefact livré

Un premier défaut de taille venait du quad synthétique : pour 8×5
coins intérieurs, la mire mesure 9×6 cases, soit **360×240 mm**. La marge de
`board_quad_object` passe de 0,5 à **1 case** ; `verify_fusion.py` contrôle cette
étendue en espace objet. Régénérer les sessions factices existantes pour voir
le nouveau bord (`MEDIAMTX_FFMPEG_BIN=./ffmpeg ./.venv/bin/python fake_session.py`).
Le fond reste invalide ; aucun plan synthétique de fond n'est ajouté.

Un second défaut concernait **la taille des cases à l'intérieur du nuage**, et
non son contour : la caméra `PerspectiveCamera` de Drei recalculait une
projection symétrique ToF à chaque rendu React, après l'installation du frustum
RGB. Son effet appelle `updateProjectionMatrix()` même avec `manual` ; ce
marqueur ne protège que des mises à jour automatiques de Fiber. À 3837×1956,
ce remplacement donne une échelle de **0,840×** et supprime le décentrage RGB.
`OverlayCamera` possède désormais seule la caméra et ses deux matrices
(projection et inverse), en fusion comme en mode capteur. Le recadrage
`object-fit: cover` reste celui de la vidéo.

Ce **même facteur 0,840×** subsistait ensuite sur le chemin **hors fusion**, pour
une autre raison : le frustum couleur est bâti sur la tranche de l'image
réellement visible après rognage `cover` (`coverVisibleRect`), alors que le champ
natif du capteur ToF était étalé sur toute la hauteur de l'écran sans en tenir
compte. Le nuage paraissait donc plus petit que la scène filmée dès qu'on
coupait la fusion — ce qui se lit comme un défaut d'étalonnage, alors que
l'étalonnage n'entre pas dans ce chemin. En unités `tan` rapportées à la hauteur
d'écran : `sensorH/fx_ToF = 0,9354` hors fusion contre `(videoW/A)/fy = 1,54103/A`
en fusion, soit un rapport de taille apparente de `1,6474/A`.

Hors fusion, la caméra adopte désormais le champ **effectif** de la caméra
couleur (`scaleMatchedFovDeg`, `frontend/src/lib/tofFraming.ts`), rognage
compris. Ce n'est pas un compromis : le rendu cumulait l'erreur d'échelle **et**
la parallaxe, il ne reste que la parallaxe. L'extrinsèque demeure ignorée — les
deux caméras sont supposées co-localisées, d'où un écart résiduel égal à la base
stéréo (≈ 50 mm, constant puisque c'est une translation) plus 2° de bascule.
C'est exactement ce que corrige le mode GÉOMÉTRIQUE, et l'étiquette du cadre
`CHAMP ToF` l'annonce (« NON RECALÉ ~50 mm »). Sans étalonnage exploitable les
intrinsèques couleur sont inconnues, donc l'échelle du flux l'est aussi : on
retombe sur le champ du capteur et l'étiquette le dit (« ÉCHELLE PROPRE AU
CAPTEUR »). `frontend/src/lib/tofFraming.test.ts` reproduit le 0,840× ci-dessus
à partir de la fixture, ce qui verrouille le diagnostic autant que le correctif.

Critère visuel du correctif : **passer de INACTIF à GÉOMÉTRIQUE ne change plus la
taille du nuage**, seulement son recalage. Les tests de cycle de vie montent
cette caméra réelle et contrôlent les rerendus, redimensionnements, changements
de mode, projection des 1024 points de référence et raycasting.

Après cette correction frontend : reconstruire avec `cd frontend && npm run build`,
recharger le navigateur sans cache et faire pointer **les deux publishers** sur
la même session. Sélectionner son XML via `FUSION_CALIB_FILE` avant de relancer
`server.py`. Ni ré-étalonnage, ni changement empirique d'échelle ne sont requis ;
l'erreur résiduelle de l'artefact reste celle mesurée ci-dessous.

Chiffres obtenus en rejouant la chaîne complète sur les dix paires versionnées
(`verify_fusion.py`). À citer plutôt qu'à re-deviner.

| grandeur | valeur | commentaire |
|---|---|---|
| Résolution d'étalonnage | **1280×1024** | et non 1280×960 : se tromper décale `cy` de 32 px |
| RMS couleur | 1,168 px | `calibrateCamera` |
| RMS stéréo | **2,585 px** | `stereoCalibrate` — au-delà du seuil de 1,5 px |
| Reprojection par paire | RMS 4,4 → 9,6 px | max 7,5 → 13,7 px |
| Reprojection globale | **6,51 px** | max 13,67 px |
| Couverture radiale | **55,9 %** | cible ≥ 60 % |
| Cellules visitées | **1 sur 9** | les dix mires cadrées dans le même tiers de l'image |
| Étendue d'échelle | 1,97× | cible ≥ 2,5× |
| Base | ~47 mm | les deux optiques |
| Bascule | ~1,9° | quasi-alignées |

**Traduction physique** : ~6,5 px à fx = 830 et 600 mm ≈ **4,3 mm de décalage
latéral**, et ≈ 22 mm à 3 m.

### Le défaut à connaître avant de regarder l'écran

La mire n'a jamais atteint les bords du cadre : les coins observés couvrent des
rayons de 10 à 483 px (médiane **173 px**) alors que le coin de l'image est à
865 px. Or le modèle de distorsion (`k1 = −0,351`, `k2 = +0,266`) déplace :

| rayon | déplacement |
|---|---|
| 173 px (médiane observée) | ~3 px |
| 483 px (max observé) | −43 px |
| 744 px | **−82 px** |

Le modèle est donc **extrapolé sur les 44 % externes du rayon**, où il doit
prédire une correction 25 fois plus grande que tout ce que les données ont montré.

**Conséquence à assumer et à afficher** : la fusion sera juste au centre et
**dérivera visiblement vers les bords**. Ce n'est pas un défaut du code, et
l'interface doit le dire (avertissements `low_coverage` et `high_rms`), sinon
l'opérateur accusera l'implémentation. C'est aussi ce qui fait passer le guidage
de couverture de l'assistant (Phase 2) de « confort » à **exigence**.

### Un piège de test qui en découle

`verify_fusion.py` est **aveugle à la distorsion** : la supprimer entièrement de
la projection ne change le résultat que de 6,2 → 6,4 px, parce que les mires
occupent les rayons où le modèle ne déplace que ~3 px, noyés sous les 6,5 px
d'erreur propre de l'étalonnage. Le script l'imprime lui-même dans sa sortie.

Le contrôle qui verrouille réellement la distorsion est le **test frontend contre
`cv2.projectPoints` sur des points répartis dans toute l'image** (étape F,
ci-dessous). Il est donc obligatoire, pas optionnel.

En revanche, le contrôle négatif montre que le test attrape tout le reste par un
ordre de grandeur : rotation transposée 62 px, extrinsèque inversée 120 px,
translation en m au lieu de mm 57 px, translation de signe opposé 113 px, points
en mètres 41 000 px.

---

## 3. Format de l'artefact

`camera_utils/ColorAndDepthFusion/calibration_<sérieBlaze>_<idCouleur>.xml`, au
format OpenCV `FileStorage`.

Les **six nœuds d'origine** (écrits par l'échantillon Basler, inchangés pour que
`fusion.py` continue de fonctionner) :

| nœud | contenu |
|---|---|
| `colorCameraMatrix` | 3×3, intrinsèques couleur |
| `colorDistortion` | 1×5, Brown-Conrady `k1 k2 p1 p2 k3` |
| `blazeCameraMatrix` | 3×3, **non résolu** — recopié de `capture_metadata.json` |
| `blazeDistortion` | 1×5, nul par construction |
| `rotation` | 3×3, **blaze → couleur** |
| `translation` | 3×1, **en millimètres** |

**Sens de l'extrinsèque — le n°1 des inversions.** `cv2.stereoCalibrate` reçoit
la blaze en caméra 1, donc :

```
X_couleur = rotation · X_blaze + translation        (translation en mm)
```

C'est ainsi que `fusion.py` l'utilise, et c'est expédié **explicitement** dans le
JSON (`extrinsics.from` / `.to`) plutôt que laissé en convention tacite.

Les **nœuds de métadonnées** ajoutés : `schemaVersion`, `calibSource`,
`colorImageWidth/Height`, `blazeImageWidth/Height`, `calibFlags`,
`rmsColor`/`rmsStereo`/`rmsSource`, `pairCount`, `coverageRadialPct`,
`coverageCellsVisited`, `coverageAreaSpan`, `coverageBBox`,
`chessboardRows/Cols/FieldSize`, `blazeSerial`, `colorDeviceId`,
`blazeCoordinateScale`.

`colorImageWidth/Height` est **le manque bloquant** qui a motivé tout ceci : sans
la résolution, un point principal de (680,9 ; 490,6) veut dire une chose sur une
trame 1280×1024 et autre chose, décalée de 32 px, sur une 1280×960 — et rien dans
les six nœuds d'origine ne dit laquelle.

### L'artefact versionné a été ANNOTÉ, pas re-résolu

`annotate_calibration.py` ajoute ces nœuds à un artefact existant **sans refaire
de solve**, et travaille au niveau **octets** (splice avant `</opencv_storage>`)
de sorte que les six nœuds résolus sont byte-identiques *par construction* —
prouvé par un `git diff` de **27 ajouts, 0 suppression**.

Pourquoi ne pas simplement relancer `calibration.py` : `calibrateCamera` et
`stereoCalibrate` sont itératifs (Levenberg-Marquardt) et **non reproductibles au
bit près** d'une version d'OpenCV ou d'un ordonnancement de threads à l'autre.
Relancer déplace les valeurs dans leurs derniers chiffres (fx 830,61931016 →
830,61931000 ; translation de 2,8 µm ; rotation de 0,0003°). Physiquement c'est
nul — 4·10⁻⁶ pixel — mais ça réécrit l'étalonnage d'un collègue, ce qui est du
bruit indistinguable d'un vrai changement en revue.

**`createdAt` est délibérément absent** de l'artefact versionné : on ne sait pas
quand ses matrices ont été produites, et y inscrire la date du jour serait un
mensonge sur la provenance. L'interface affiche « inconnue ». La provenance des
deux RMS, elle, est écrite dans le fichier (`rmsSource`).

---

## 4. Le bloc `fusion` sur `/ws/depth`

### Pourquoi ce canal

Transporté dans `depth_state`, pas sur `/ws/gimbal`, pour trois raisons :

1. le consommateur est le même code que les frames (`useDepthLink`) — le mettre
   ailleurs forcerait une jonction entre deux hooks pour rendre une seule image ;
2. `depth_state` a déjà la sémantique voulue : instantané à la connexion, puis
   rediffusion sur changement. C'est le raisonnement « intrinsèques dans chaque
   frame » appliqué à un état qui ne change presque jamais ;
3. la raison décisive : `camera_state` sur `/ws/gimbal` est répété à chaque tick
   de rapport (`REPORT_S = 0,5 s`) et ce broadcast est **séquentiel à 50 Hz**. Un
   bloc de ~1 ko y serait soit répété pour rien, soit un one-shot — et
   `/ws/gimbal` n'a **aucun** patron de one-shot.

**Le protocole binaire de profondeur ne bouge pas d'un octet** : l'en-tête 56
octets et son miroir `frontend/src/lib/depthFrame.ts` sont intacts.

### Forme

```json
"fusion": {
  "status": "ok", "rev": 1, "source": "sample", "path": "...", "schema": 1,
  "color": {"width":1280,"height":1024,"fx":830.619,"fy":830.619,
            "cx":680.945,"cy":490.614,
            "dist":[-0.35122,0.26560,0,0,0], "dist_model":"plumb_bob_5"},
  "depth": {"width":640,"height":480,"fx":513.148, "...": "..."},
  "extrinsics": {"from":"depth","to":"color","row_major":true,
                 "rotation":[[...],[...],[...]],
                 "translation_mm":[-46.813,4.953,-16.834]},
  "quality": {"rms_color_px":1.168,"rms_stereo_px":2.585,"pair_count":10,
              "coverage_radial_pct":55.9,"coverage_cells_visited":1,
              "created_at":null,"calib_flags":"..."},
  "chessboard": {"rows":8,"cols":5,"field_size_mm":40},
  "devices": {"blaze_serial":"25579706","color_device_id":"22474043"},
  "depth_scale_mm": 0.15259, "baseline_mm": 49.99, "tilt_deg": 2.0,
  "stream": null,
  "warnings": ["high_rms","low_coverage","sample_calibration"]
}
```

Décisions portées par cette forme :

- la clé est **toujours présente** : son absence signifie « serveur antérieur à
  cette version », son `status` signifie « pas d'étalonnage ». Deux choses
  distinctes, que le frontend doit pouvoir distinguer ;
- `fy` est expédié même quand il vaut `fx` : `CALIB_FIX_ASPECT_RATIO` peut
  disparaître d'un futur étalonnage, et le consommateur ne doit pas coder en dur
  l'hypothèse « pixels carrés » ;
- l'unité est **dans le nom de la clé** (`translation_mm`), comme `near_mm` /
  `scale_mm` dans `depth_link.py` ;
- `row_major: true` — trois personnes sur quatre transposent une 3×3 qui traverse
  du JSON vers un `THREE.Matrix3`, qui est column-major à la construction ;
- `quality.*` à `null` plutôt qu'absent : l'interface affiche « inconnue », pas
  « 0 » ;
- `warnings` est une liste de **slugs stables**, traduits côté frontend — jamais
  de phrases sur le fil ;
- `stream` est une **contre-vérification**, jamais une entrée de calcul :
  l'autorité sur la taille réellement affichée est `HTMLVideoElement.videoWidth`,
  côté navigateur, parce que c'est ce que le décodeur H.264 rend vraiment.

### États

| `status` | condition | effet attendu côté frontend |
|---|---|---|
| `ok` | artefact lu, six matrices valides, taille couleur connue | fusion active |
| `degraded` | taille couleur inconnue | fusion refusée, bandeau explicite |
| `missing` | aucun candidat, ou `FUSION_CALIB_FILE` inexistant | bouton « Étalonner » |
| `unreadable` | XML mal formé, nœud manquant, dimensions incohérentes | message avec chemin + cause |
| `disabled` | `FUSION_ENABLED=0` | fusion masquée |
| `mismatch` | série blaze ≠ `depth_hello` | **fusion refusée** — l'extrinsèque d'un autre montage produit un recalage plausible et faux, pire que pas de recalage |

`warnings` cumulables (n'empêchent pas `ok`) : `color_size_from_png`,
`color_size_unknown`, `quality_unknown`, `ambiguous_candidates`, `size_mismatch`,
`color_serial_mismatch`, `blaze_intrinsics_mismatch`, `low_coverage`, `high_rms`,
`few_pairs`, `sample_calibration`, `schema_newer`.

### Pourquoi `xml.etree` et pas cv2

`server.py` n'importe ni cv2 ni numpy, et doit le rester : `import cv2` coûte
~100 Mo de RSS et ~1 s d'import dans le process qui doit rester debout, ce qui est
du budget réel sur Orin Nano — et surtout ça garde `server.py` **démarrable et
testable sur un poste sans opencv**, ce qui est la condition du mode rejeu.
`opencv-python` **est** dans `requirements.txt` : la contrainte est de ne pas
l'importer dans le process aiohttp, pas de l'installer.

Deux pièges du format, tous deux vérifiés sur l'artefact réel : OpenCV écrit les
**chaînes entourées de guillemets** (`<blazeSerial>"25579706"</blazeSerial>` —
sans les retirer, aucune comparaison de série ne peut réussir), et les littéraux
flottants sont de la forme `40.` ou `0.`.

### Résolution du chemin de l'artefact

1. `FUSION_CALIB_FILE` — explicite, gagne toujours. Absent du disque = **erreur de
   configuration**, pas un repli silencieux ;
2. `FUSION_CALIB_DIR` (défaut `<racine>/calibration/`, **hors dépôt**) — là où
   l'assistant de la Phase 2 écrira. Sélection par `WEBRTC_BLAZE_SERIAL`, sinon
   le candidat unique, sinon le plus récent avec un avertissement listant tout ;
3. `camera_utils/ColorAndDepthFusion/` — l'échantillon **versionné**, rapporté
   comme `source: "sample"`. C'est ce qui fait marcher le rejeu sur un poste
   vierge sans copie manuelle.

---

## 5. Mode rejeu — développer et démontrer sans Jetson

**Le constat qui le rend nécessaire** : les `blaze_N.png` versionnées sont des
images d'**intensité**, pas des cartes de portée. Il n'existe donc aucune
profondeur réelle dans le dépôt.

**La solution** : la mire est un plan, et `solvePnP` en donne la pose exacte dans
le repère blaze. On reconstruit donc la profondeur que la blaze *aurait* mesurée
(`plane_depth.py`), et le nuage projeté dans l'image couleur **doit** retomber sur
la mire photographiée de `color_N.png`. Le recalage devient un critère
**binaire**, vérifiable au pixel, sans matériel.

Trois choix qui font la valeur diagnostique :

- **hors de la mire, la profondeur est invalide** (0), pas un plan de fond. Un
  fond synthétique remplirait l'écran et masquerait une erreur de recalage en
  donnant au nuage l'air correct. On veut un **rectangle isolé** qui doit se poser
  sur la mire. (`FUSION_REPLAY_BACKDROP_MM` en ajoute un si besoin.)
- **le quad est étendu d'une demi-case** : `findChessboardCorners` ne rend que les
  coins *intérieurs*, la feuille dépasse de 20 mm de chaque côté. Sans la marge,
  le rectangle serait plus petit que la mire visible et la comparaison à l'œil
  serait trompeuse.
- `plane_depth.py` est importé **à la fois** par `depth_replay.py` et par
  `verify_fusion.py` : c'est ce partage qui fait que le générateur de rejeu est
  lui-même validé numériquement, plutôt que pris sur parole.

**`Range` est la profondeur sur l'AXE OPTIQUE**, pas la distance radiale (établi
par comparaison pixel à pixel dans `blaze_camera.py`) : aucune correction en
1/‖rayon‖, sinon le rejeu contredirait le vrai capteur.

Le rejeu parle le **vrai** protocole via `depth_link.DepthLink` — vérifié :
`RDP1` 160×120, 38 456 octets, exactement la taille documentée pour la densité
moyenne, intrinsèques dans l'en-tête. `DepthLink._describe` rend déjà `None`
quand `describe()` est absent et sa docstring cite « capture factice dans un
test » : **le chemin fixture était déjà prévu dans le code de production.**

Côté navigateur, le PNG couleur est servi sur `/fusion/replay/color.png` et
annoncé dans `fusion.replay`. Le frontend devra en faire un vrai `MediaStream`
(canvas + `captureStream`) et **non** un `<img>` : sinon `videoWidth` disparaît
et l'échantillonnage de couleur comme `coverTransform` cassent. C'est ce qui fait
du rejeu une vérification et non une maquette.

### 5.1 Deux rejeux, deux questions différentes — ils ne se remplacent pas

Depuis `ENREGISTREMENT.md`, un second rejeu existe : `DEPTH_BACKEND=recording`
rejoue des données de capteur **réellement enregistrées**. La tentation serait
d'y voir un remplacement du rejeu fixture ci-dessus. C'est l'inverse :

| Question | Outil | Pourquoi celui-là |
|---|---|---|
| Le recalage est-il **mathématiquement juste** ? | `DEPTH_BACKEND=fixture` (§5) | La mire est un plan, `solvePnP` en donne la pose exacte, donc le critère est **binaire et prouvable**. **Un enregistrement ne peut pas trancher cette question** : sur une scène réelle il n'existe aucune vérité terrain au pixel. |
| Le système se comporte-t-il **comme sur du réel** ? | `DEPTH_BACKEND=recording` | Vrai bruit ToF, vraie structure des pixels invalides (mur sans texture, spéculaire, contre-jour), vrai mouvement, vraie phase inter-capteurs — rien de quoi le synthétique n'est capable. |
| Le **pipeline entier** tourne-t-il sans matériel ? | `fake_session.py` puis `DEPTH_BACKEND=recording` | Session **factice mais géométriquement vraie** : le plan de la fixture et le `color_N.png` de la même paire, écrits par le vrai enregistreur. Exerce manifeste, index, décodage, phase inter-processus et panneaux caméra, tout en gardant le critère binaire du recalage. Ne remplace ni l'un ni l'autre : aucun bruit de capteur, aucun mouvement. |

Le recalage de l'étape G étant livré, les trois servent maintenant dans cet
ordre : la fixture prouve que la projection est juste, la session factice montre
que la chaîne complète la véhicule sans la déformer, l'enregistrement montre
comment elle tient sur une scène bruitée. Prendre l'enregistrement d'abord
ferait chercher un bug de recalage dans du bruit de capteur.

L'enregistrement copie l'étalonnage **en vigueur** à côté de lui, avec son
sha256, et `verify_recording.py` vérifie que le numéro de série de la blaze
concorde — c'est-à-dire que le rejeu annoncera `status: "ok"` et non
`"mismatch"`. Sans cette copie, un enregistrement ne porterait pas de quoi
savoir dans quel repère il a été pris.

> Au passage, un détail à ne pas redécouvrir : le nom
> `calibration_<serialBlaze>_<serialCouleur>.xml` porte la **blaze en premier**.
> C'est ce que `discover_path` suppose (préfixe
> `"calibration_" + blaze_serial + "_"`) et ce que confirme
> `capture_metadata.json` (`blaze_serial_number: 25579706` pour
> `calibration_25579706_22474043.xml`).

---

## 6. Ce qui reste à faire

### Phase 1 — frontend (étapes F et G) — ✅ LIVRÉ

*Ce qui suit décrit ce qui a été fait ; les trois corrections de l'en-tête
s'appliquent.* Deux écarts au plan initial, tous deux assumés :

- **le mini-plan orbitant garde ses UV naïfs.** Le recaler paraissait un bonus à
  faible coût, mais `PointCloudMeshScene.handleClick` retrouve la cellule
  cliquée **à partir de `event.uv`** : des UV recalés casseraient la sélection
  sans rien signaler. Ça demande de repasser par l'index de face, ce qui n'est
  plus un bonus. Le mini-plan reste donc en repère capteur — ce qui est de toute
  façon la seule option correcte pour le nuage de points, sa caméra orbitant.
- **le rejeu navigateur a été fait en dernier**, la cible de démonstration étant
  la Jetson avec les vraies caméras.

**F. Le module pur et son test.** `frontend/src/lib/fusionCalibration.ts` (même
statut que `depthFrame.ts` : pur, testable), plus **vitest** (absent du dépôt) et
la fixture `fusion_projection.json` exportée une fois par un script Python, de
sorte que le frontend n'ait jamais besoin de Python. Le test contre
`cv2.projectPoints` sur des points couvrant **toute** l'image est celui qui
verrouille la distorsion (§2).

Formulation retenue pour le rendu : **le CPU transforme chaque point dans le
repère œil couleur ET y applique un pré-gauchissement de distorsion ; la caméra
r3f reste à l'origine avec une matrice de projection pinhole décentrée.**
L'astuce : Brown-Conrady n'agit que sur `(x/z, y/z)`, donc multiplier `x` et `y`
par le facteur en **conservant `z`** fait qu'une projection pinhole pure reproduit
exactement le pixel distordu. Bénéfices : `pointsMaterial` intact, **raycasting
r3f exact au pixel** (donc `handlePointClick` et `PointCloudInspectorPanel`
inchangés), toute la discipline de tampons de `PointCloudScene.tsx` préservée, et
**une seule implémentation de la projection**, réutilisée pour les UV de la
colorisation.

Le décentrage vaut `cx − W/2 = +40,9 px` et `cy − H/2 = −21,4 px` : une caméra à
FOV symétrique se tromperait de **41 px** en horizontal. D'où la matrice de
projection personnalisée (`Matrix4.makePerspective` avec frustum asymétrique), et
les deux verrous pour empêcher r3f de l'écraser au redimensionnement
(`camera={{ manual: true }}` **et** un `useLayoutEffect` qui la réapplique).

**G. Le panneau FUSION** : bascule `INACTIF / GÉOMÉTRIQUE / COULEUR RÉELLE`,
curseur d'opacité du flux (qui remplace le `0.18` codé en dur de
`TargetingHud.tsx:314`), taille des points, case « corriger la distorsion » (le
levier de démonstration : la décocher fait sauter le nuage de 30 à 60 px en bord
de champ), le rapport d'étalonnage et les états dégradés du §4.

À corriger au passage : `SettingsPanel.tsx` et `TofPanel.tsx` réclament tous deux
le créneau droit 2.

**Devoir obligatoire** : `frontend/CLAUDE.md` impose de répercuter toute
modification visible dans `src/styleguide/` **dans le même changement** —
`InterfaceMockup.tsx`, `Anatomy.tsx`, `States.tsx`, `DataFormats.tsx`,
`PointCloud.tsx` (dont le texte décrit encore le nuage comme non recalé),
`docTokens.ts`, `Icons.tsx`, `LangageHud.tsx`, `Motion.tsx`.

### Phase 2 — assistant d'étalonnage (étapes H à J) — ✅ LIVRÉ

Ne dépend que du bloc `fusion`. **Détecter la mire dans `Range` est impossible** :
une feuille plane n'a aucun contraste de profondeur. L'intensité blaze est donc
indispensable, mais **activée seulement pendant la session** (§1.4, point 1).

*Ce qui suit décrit ce qui a été fait.* Trois écarts au plan initial, tous
mesurés plutôt que supposés :

- **le mode étalonnage vit DANS les deux publishers**, pas dans un troisième
  process. L'exclusivité GigE (§1.3) rendrait un `calib_publisher.py` séparé
  auto-destructeur : il devrait arracher la acA1300 à `mediamtx_publisher.py`,
  c'est-à-dire couper le flux couleur au moment précis où l'opérateur en a
  besoin pour viser. Conséquence assumée et affichée : le flux de **profondeur**
  est suspendu pendant une session (Intensity remplace Range), le flux **vidéo**
  ne s'arrête jamais.
- **les aperçus sont des JPEG réduits à 640 px (~50 ko), pas des PNG plein
  cadre.** Le « ~500 ko » qui justifiait la socket dédiée ci-dessous est la
  taille de l'ARTEFACT écrit sur disque, que `calibration.py` relira ; la
  vignette affichée n'a aucune raison de le payer. La socket dédiée reste
  justifiée — même à 300 ko/s, ça n'a rien à faire dans le broadcast gimbal à
  50 Hz.
- **le critère « ≥ 2 poses inclinées » est un rapport de CÔTÉS opposés, pas de
  diagonales.** Le choix évident est le mauvais : une mire basculée autour de
  son propre axe garde ses deux diagonales égales, donc un test diagonal est
  aveugle au cas le plus courant. Mesuré sur les dix paires de référence, la
  pose 4 vaut 1,04 en diagonale (« à plat ») et 1,27 en côtés (nettement
  inclinée). Seuil `MIN_TILT_RATIO = 1.15`. **L'échantillon livré passe ce
  critère** (7 poses sur 10) : il échoue sur les quatre autres.

- **H** (matériel requis pour la VALIDATION, écrit et testé à nœuds bouchonnés) :
  `blaze_camera.py` — extraire
  `_set_components(range_on, intensity_on)` en gardant le comportement de
  production **strictement inchangé par défaut**, ajouter
  `enter/exit_calibration_mode()` (`ExposureTime=250`, `GammaCorrection=False`
  comme `capture_images.py`, indispensables au sous-pixel) et `read_intensity()`.
  **Piège** : les nœuds `Scan3d*` sont indexés par le composant sélectionné —
  toute manipulation de `ComponentSelector` doit se terminer par un retour
  explicite sur `"Range"`, sinon les intrinsèques diffusées deviennent
  silencieusement fausses.
- **I** : `calib_link.py` + `GET /ws/calib` (socket dédiée — voir la correction
  sur la taille des aperçus ci-dessus). Les publishers encodent, `server.py` ne
  décode jamais rien : la contrainte « ni cv2 ni numpy dans le process aiohttp »
  tient, et un test la vérifie. **Développé sans caméra** avec
  `calib_replay.FixtureCalibSource`, qui rejoue les dix paires versionnées par
  le MÊME code de capture que sur la Jetson.
- **J** : `calibration.py --json` en **sous-process** — `stereoCalibrate`
  sur 15 paires est un appel synchrone de plusieurs secondes **qui tient le GIL**,
  et dans la boucle aiohttp il gèlerait le broadcast à 50 Hz, le proxy WHEP et le
  relais de profondeur. Écriture atomique (`.tmp` + `os.replace`, idiome de
  `_save_camera_settings`), `.bak` horodaté, puis rechargement à chaud.

**La fonctionnalité la plus importante de la Phase 2 est le guidage de
couverture**, puisque c'est le défaut chiffré de l'artefact actuel : grille 3×3
(≥ 5 cellules dont ≥ 2 de bord), couverture radiale ≥ 60 %, étendue d'aires
≥ 2,5×, ≥ 2 poses nettement inclinées. `calib_solve` refusé tant que ce n'est pas
atteint, sauf override explicite.

Il vit **à deux endroits, délibérément** : `calibration.py` en reste l'autorité
hors ligne (numpy, la garde qui refuse d'écrire), et `calib_coverage.py` le
refait en **bibliothèque standard pure** pour que `server.py` l'affiche en
direct sans tirer cv2 dans le process aiohttp. La duplication est rendue sûre
par un test qui compare les deux sur les dix paires versionnées ET sur des poses
synthétiques — mêmes cellules, mêmes ratios à 1e-6, mêmes slugs, et les neuf
seuils comparés un à un. C'est la troisième fois que ce dépôt tranche ainsi
(`METADATA_FILENAME`, `MAX_RMS_STEREO_PX`).

Ce que l'assistant ajoute à `--check`, et qui justifie le chantier : la grille se
remplit **pendant que l'opérateur tient encore la mire**, et met en évidence la
cellule à viser ensuite — de bord d'abord. Hors ligne, `--check` dit où l'on
n'est pas allé une fois le montage démonté.

### 6.3 Ce que l'assistant NE prouve pas sans matériel

À valider le jour de la Jetson, et à ne pas supposer d'ici là :

1. l'étape H en entier — existence de `ComponentType_Intensity` sur ce
   firmware, inscriptibilité de `ComponentEnable`/`PixelFormat`/
   `GammaCorrection` pendant l'acquisition, durée réelle de la coupure du flux
   de profondeur, et bande passante (+98 Mbit/s). `enter_calibration_mode()`
   **vérifie et rapporte** (`intensity_unsupported`) plutôt qu'il ne suppose, et
   le repli *StopGrabbing → reconfigurer → StartGrabbing* est écrit d'avance ;
2. la règle des 60 ms. En rejeu, l'écart mesuré est de 5 à 8 ms **par
   construction** — les deux sources lisent des fichiers. Le seuil n'est donc
   exercé que par les tests, avec des horodatages injectés ;
3. le bruit ToF, le mouvement réel, le bavement d'occlusion aux silhouettes ;
4. l'alignement visuel bout-en-bout, seul critère d'acceptation véritable.

Ce qui EST prouvé sans matériel : dix poses capturées par le code qui tournera
sur la carte, le guidage de couverture qui converge sur les chiffres du §2
(54,2 %, 1 cellule sur 9, étendue 1,97×), le refus documenté, puis — sous
`--force` — un VRAI XML résolu par `cv2.stereoCalibrate` retombant sur
**RMS 1,168 / 2,585 px**, déployé atomiquement et relu par le chargeur de
production, avec `fusion.source` qui passe de `sample` à `runtime` **dans
l'onglet ouvert, sans rechargement de page**.

### 6.2 Le risque sous-estimé de la Phase 2 : la synchronisation

`capture_images.py` déclenche les deux caméras par **trigger logiciel**, donc la
paire est simultanée. Dans l'assistant, elles tournent **librement dans deux
process sans trigger commun**, à 30 et 20 fps. Une mire à 10 cm/s se décale de
3 mm entre les deux prises, et l'extrinsèque encaisse l'erreur — c'est justement
ce qui manque le plus à l'artefact actuel.

Deux atténuations, **les deux nécessaires** : saisir 3 frames consécutives et
rejeter si un coin dérive de plus de 0,3 px (garantit la quasi-simultanéité *et*
améliore le sous-pixel en moyennant) ; rejeter une paire dont l'écart
d'horodatage dépasse ~60 ms (les deux captures portent déjà une horloge murale sur
la même base que `/time`).

---

## 7. Fichiers

**Créés (Phase 1)** — `fusion_calibration.py` (chargeur, stdlib pure),
`test_fusion_calibration.py` (40 tests), `depth_replay.py`,
`camera_utils/ColorAndDepthFusion/plane_depth.py`,
`camera_utils/ColorAndDepthFusion/verify_fusion.py`,
`camera_utils/ColorAndDepthFusion/annotate_calibration.py`.

**Créés (Phase 2)** — `calib_detect.py` (détection, dérive, moyenne, vignette),
`calib_coverage.py` (jumeau stdlib du guidage), `calib_solver.py` (sous-process
+ déploiement atomique horodaté), `calib_link.py` (lien des publishers),
`calib_replay.py` (source fixture), `test_calib.py` (46 tests) ;
`frontend/src/lib/calibState.ts` (+ son test vitest),
`frontend/src/hooks/useCalibLink.ts`, `frontend/src/hooks/CalibWizardContext.ts`,
`frontend/src/components/CalibrationWizard.tsx`.

**Modifiés (Phase 2)** — `server.py` (socket `/ws/calib`, état de session,
appariement, couverture, solve/adopt, rechargement à chaud), `depth_publisher.py`
et `mediamtx_publisher.py` (câblage du lien d'étalonnage, sources fixture et
réelle derrière le même aiguillage d'environnement), `blaze_camera.py`
(`configure_components`, `enter/exit_calibration_mode`, `read_intensity`),
`basler_camera.py` (`read_latest_stamped` — sans horodatage de capture, la règle
des 60 ms mesurerait la latence de sondage),
`camera_utils/ColorAndDepthFusion/calibration.py` (`solve()` rendant un dict,
`--json`, verdict en couples (slug, phrase), critère d'inclinaison),
`frontend/src/components/panels/FusionPanel.tsx` (bouton ÉTALONNER),
`frontend/src/App.tsx`, et les sections `Anatomy` / `States` / `Motion` /
`Controls` / `DataFormats` du guide de design.

**Modifiés (Phase 1)** — `server.py` (bloc `fusion`, `_color_geom_from_report`,
garde anti-chatter sur `camera_rev`, route de rejeu), `basler_camera.py`
(`_read_geometry` lit les offsets ; `_geometry_compare_keys` pour que
`_assert_geometry_unchanged` ne compare **que** `Width`/`Height`/`PayloadSize` —
un offset ne change pas la charge utile et ne doit pas devenir une erreur
fatale), `camera_utils/ColorAndDepthFusion/calibration.py`,
`camera_utils/ColorAndDepthFusion/capture_images.py`.

**Supprimé** — `camera_utils/calibration_25579706_22474043.xml`, doublon
byte-identique sans aucun lecteur. Deux copies d'un artefact d'étalonnage sont le
pire mode de défaillance possible quand on construit un chargeur par glob.

### Corrections apportées aux scripts Basler

Ces deux fichiers gardent leurs commentaires **en anglais** (les ajouts existants
de l'équipe le sont déjà — cohérence locale). Quatre défauts corrigés :

1. `calibration.py` faisait `from capture_images import METADATA_FILENAME`, et
   `capture_images.py` importe `harvesters` au niveau module : le script documenté
   « aucune connexion caméra requise » **ne pouvait pas démarrer** sans la pile
   GenICam. La constante est désormais locale.
2. Les images étaient écrites dans le **cwd** alors que les métadonnées allaient
   dans le **répertoire du script** : capturer depuis la racine du dépôt
   éparpillait les entrées et la calibration ne trouvait ensuite aucune paire.
3. `if len(obj_points) > 1` autorisait un solve à **2 paires** pour 15 degrés de
   liberté — porté à ≥ 8, avertissement sous 10.
4. `color_shape` était écrasé à chaque itération : c'était la forme de la
   *dernière* paire lisible qui partait dans `calibrateCamera`. Sans effet quand
   les dix images concordent, faux dès qu'une image dépareillée traîne dans le
   dossier — désormais vérifié et refusé.

`capture_images.py::save_metadata` enregistre en plus
`blaze_coordinate_scale` (0,15259 — le rejeu en a besoin, et il n'était connu
qu'en lisant `blaze_camera.py`), `blaze_invalid_data_value`,
`blaze_width`/`blaze_height`.

---

## 8. Commandes

### Environnement

Le poste de développement n'avait pas `aiohttp`. Un venv dédié (déjà couvert par
`.gitignore`) :

```powershell
python -m venv .venv
.venv\Scripts\python.exe -m pip install "aiohttp>=3.9,<4" "opencv-python==4.12.0.88" numpy
```

`pypylon` et `harvesters` sont inutiles sans caméra. Sur la Jetson, l'environnement
habituel du dépôt suffit.

### Tests

```powershell
python -m unittest tests.test_fusion_calibration tests.test_sensor_recording
python -m unittest discover -s camera_utils/ColorAndDepthFusion -p "test_*.py" -v
.venv\Scripts\python.exe camera_utils\ColorAndDepthFusion\verify_fusion.py
```

Côté frontend — le contrôle qui **verrouille la distorsion** (§2) :

```powershell
# Régénère la fixture depuis cv2.projectPoints (rarement nécessaire :
# seulement si l'artefact d'étalonnage change).
.venv\Scripts\python.exe camera_utils\ColorAndDepthFusion\export_projection_fixture.py
cd frontend; npm test
```

1024 cas répartis dans tout le champ atteignable, dont 109 au-delà du rayon que
l'étalonnage a réellement observé (483 px) — là où le modèle déplace jusqu'à
82 px. Tolérance 10⁻⁶ px. Le script d'export **refuse d'écrire** une fixture qui
ne solliciterait pas la distorsion, et le test porte quatre contrôles négatifs
(rotation transposée 71 px, extrinsèque inversée 229 px, translation en mètres
117 px, translation de signe opposé 215 px) sans lesquels il passerait aussi sur
une implémentation qui recopierait ses réponses.

### Rejeu (deux terminaux, aucune caméra)

```powershell
$env:FUSION_REPLAY="1"; $env:PORT="8110"; $env:WEBRTC_PORT="8110"; .venv\Scripts\python.exe server.py
```

```powershell
$env:DEPTH_WS_URL="ws://localhost:8110/ws/depth"; .venv\Scripts\python.exe -m record_replay.depth_replay
```

Puis `http://localhost:8110`, en **allumant le toggle nuage de points** (rien
n'est émis tant que personne n'est abonné — c'est voulu). Attendu aujourd'hui : un
rectangle plan à ~65 cm, distances 628–676 mm. Le recalage sur la vidéo viendra
avec l'étape G.

### Ré-étalonner hors ligne

1. Imprimer la mire en **A3**, mesurer les cases au pied à coulisse : **40 mm**
   exactement (ne pas se fier à « taille réelle » dans le dialogue d'impression).
   Si la dimension diffère, corriger `field_size` dans `capture_images.py`.
   Coller la feuille sur un support **rigide et plat**. Fixer les deux caméras
   rigidement et ne plus modifier leur position pendant toute la capture.
2. Capturer **10 à 15 paires**. Utiliser la grille 3×3 comme liste : au moins
   **5 cellules**, dont **2 de bord**, et atteindre les coins du cadre tout en
   gardant la mire entièrement visible dans les deux caméras. Prévoir au moins
   deux poses nettement inclinées et un rapport d'aires **≥ 2,5×** entre les
   poses proches et lointaines. Les inclinaisons restent un contrôle opérateur.
3. Avant de démonter, lancer `--check` sur **le même répertoire**. La grille
   indique `[X]` pour les cellules visitées et `[ ]` pour celles à compléter.
   Le rayon utilise le centre de l'image comme approximation du point principal.
   Tant que le code de sortie est non nul, ajouter des paires. Ce contrôle ne
   résout rien et n'écrit rien, même avec `--force`. Il impose aussi ≥ 8 paires
   exploitables et une couverture radiale ≥ 60 %.
4. Résoudre sans `--check`, puis vérifier la chaîne avec `verify_fusion.py` sur
   ce répertoire. Après résolution, les mêmes seuils de couverture utilisent
   le point principal estimé ; un **RMS stéréo > 1,5 px** interdit également
   l'écriture. Le code de sortie est non nul et l'ancien artefact est conservé.
   `--force` permet explicitement une écriture malgré ces défauts (le minimum
   de 8 paires reste nécessaire au solveur). Le vert de `verify_fusion.py`
   mesure la cohérence de chaîne, pas une validation sur des poses indépendantes.
5. Déployer **le XML et `capture_metadata.json`** dans `<racine>/calibration/`
   (ou `FUSION_CALIB_DIR`), puis recharger la pile et vérifier `source=runtime`
   et la disparition de `sample_calibration` dans le HUD. Une variable
   `FUSION_CALIB_FILE` explicite reste prioritaire : la retirer ou l'actualiser.

Exemple Linux, depuis la racine du projet :

```bash
session="calibration/$(date +%Y%m%d_%H%M%S)"
./.venv/bin/python camera_utils/ColorAndDepthFusion/capture_images.py --image-dir "$session"
./.venv/bin/python camera_utils/ColorAndDepthFusion/calibration.py --check --image-dir "$session"
# Seulement une fois le contrôle accepté :
./.venv/bin/python camera_utils/ColorAndDepthFusion/calibration.py --image-dir "$session"
./.venv/bin/python camera_utils/ColorAndDepthFusion/verify_fusion.py --image-dir "$session"
# Après vérification : remplacer <serials> par les identifiants du XML produit.
cp "$session/calibration_<serials>.xml" calibration/
cp "$session/capture_metadata.json" calibration/
```

Sans `--image-dir`, la capture crée un nouveau `<racine>/calibration/<horodatage>/`
(et affiche son chemin). Le solveur a lui aussi un défaut neuf : sans chemin
explicite vers une capture existante, il échoue en demandant ses métadonnées.
Il ne sélectionne jamais implicitement une ancienne session. `calibration/`
est **ignoré par Git** : hors versionnement, mais situé sous la racine du projet.
Relancer la capture sur le même répertoire ajoute des indices sans écraser les
PNG existants ; conserver le même montage. Écrire dans le répertoire versionné
`camera_utils/ColorAndDepthFusion/`, y compris par un lien symbolique, est refusé
sauf `--force` : ces dix paires sont la vérité terrain du travail sans matériel.

Contrôle négatif attendu sur l'échantillon :

```bash
./.venv/bin/python camera_utils/ColorAndDepthFusion/calibration.py --check \
    --image-dir camera_utils/ColorAndDepthFusion
# Sortie 1 : couverture insuffisante, une seule cellule visitée.
```

### Variables d'environnement

| variable | défaut | rôle |
|---|---|---|
| `FUSION_CALIB_FILE` | *(vide)* | chemin explicite de l'artefact ; son absence du disque est une **erreur** |
| `FUSION_CALIB_DIR` | `<racine>/calibration` | répertoire d'exécution, hors dépôt |
| `FUSION_ENABLED` | `1` | `0` neutralise le bloc (`status: "disabled"`) |
| `FUSION_REPLAY` | `0` | **développement seulement** : sert le PNG de fixture et publie `fusion.replay` |
| `FUSION_REPLAY_DIR` | `camera_utils/ColorAndDepthFusion` | répertoire des fixtures |
| `FUSION_REPLAY_PAIR` | `0` | index de la paire rejouée |
| `FUSION_REPLAY_BACKDROP_MM` | *(vide)* | plan de fond synthétique — désactivé par défaut |

Assistant d'étalonnage :

| variable | défaut | rôle |
|---|---|---|
| `CALIB_ENABLED` | `1` | `0` : le publisher n'ouvre pas de lien `/ws/calib` |
| `CALIB_WS_URL` | déduit de l'URL du publisher | socket de l'assistant |
| `CALIB_PREVIEW_HZ` | `3` | cadence des aperçus ; rien n'est encodé sans abonné |
| `CALIB_ROWS` / `CALIB_COLS` / `CALIB_FIELD_SIZE_MM` | `8` / `5` / `40` | géométrie de la mire, annoncée dans le `hello` ; le serveur refuse une session où les deux publishers n'annoncent pas la même |
| `CALIB_MAX_DRIFT_PX` | `0.3` | dérive de coin tolérée entre les 3 frames (§6.2) |
| `CALIB_MAX_SKEW_MS` | `60` | écart d'horodatage toléré entre les deux prises (§6.2) |
| `CALIB_SOLVE_TIMEOUT_S` | `180` | plafond du sous-process de résolution |

Les sessions sont écrites dans `FUSION_CALIB_DIR/<horodatage>/`, et l'adoption
déploie dans `FUSION_CALIB_DIR/` en renversant l'artefact précédent en
`.bak.<horodatage>` — **horodaté**, parce qu'un `.bak` unique serait détruit par
le deuxième ré-étalonnage de la journée, c'est-à-dire le jour où l'on en a
besoin.

### Essayer l'assistant sans aucune caméra

```powershell
$env:PORT="8110"; $env:WEBRTC_PORT="8110"; .venv\Scripts\python.exe server.py
```

```powershell
$env:DEPTH_BACKEND="fixture"; $env:DEPTH_WS_URL="ws://localhost:8110/ws/depth"
.venv\Scripts\python.exe depth_publisher.py
```

```powershell
$env:WEBRTC_CAMERA_BACKEND="testpattern"; $env:WEBRTC_PORT="8110"
.venv\Scripts\python.exe mediamtx_publisher.py
```

Puis `http://localhost:8110`, panneau **FUSION** → bouton **ÉTALONNER**.
Dix poses sont disponibles ; au-delà, la source refuse (`exhausted`) plutôt que
de reboucler — dix paires rejouées deux fois donneraient une couverture
inchangée et un solveur convaincu d'avoir vingt observations indépendantes.

**Attendu, et c'est le contrôle négatif du §8** : après dix poses la couverture
plafonne à 54,2 % pour 1 cellule sur 9, et « RÉSOUDRE » reste barré. Le chemin
de succès s'exerce par « RÉSOUDRE MALGRÉ LES DÉFAUTS », qui produit un vrai
artefact.

Rejeu d'un enregistrement **réel** (§5.1, détail complet dans
`ENREGISTREMENT.md`) :

| variable | défaut | rôle |
|---|---|---|
| `DEPTH_BACKEND` | `blaze` | `recording` (enregistrement réel) ou `fixture` (le plan synthétique du §5) |
| `WEBRTC_CAMERA_BACKEND=replay` | — | source vidéo rejouée, sans pypylon |
| `REPLAY_DIR` | *(vide)* | répertoire de session — requis par les deux |
| `REPLAY_START_MS` | `0` | démarrer au moment intéressant du clip |
| `REPLAY_ACCEPT_PARAMS` | `0` | `1` = le panneau caméra accepte les écritures et les ÉCHOE (aucun effet sur les pixels) — pour développer l'UI optimiste sans matériel |

Et pour **fabriquer** ce `REPLAY_DIR` sans caméra : `python fake_session.py`
(§5.1, variables `FAKE_*` dans `ENREGISTREMENT.md` §1).

---

## 9. Pièges rencontrés, à ne pas repayer

- **Un `server.py` resté vivant d'un test précédent garde le port** et fait
  répondre l'ancienne configuration : trois états dégradés semblaient tous
  renvoyer `ok`. Tuer le process et vérifier que le port est libre entre deux
  cas, ou utiliser un port distinct par cas.
- **Fins de ligne** : l'artefact est en CRLF. Le lire en mode texte en Python le
  ramène en LF, et le réécrire produit un diff touchant les 42 lignes sans
  qu'aucune valeur n'ait bougé. `annotate_calibration.py` travaille en octets.
- **`%.17g` rend `40.0` sous la forme `40`**, que tout lecteur reparse en entier.
  OpenCV écrit `40.` justement pour ça.
- **Le rejeu et `depth_publisher.py` sont mutuellement exclusifs** ; le serveur
  journalise « Second publisher profondeur annoncé » quand on l'oublie.
- **`camera_rev` bouge à ~2 Hz** : rediffuser `depth_state` dessus ajouterait un
  broadcast à 2 Hz sur tous les onglets pour une valeur identique. D'où le garde
  sur le triplet `(width, height, serial)`, seul couplage entre les deux sockets.

---

## 10. Documentation restant à mettre à jour

- `README.md` — nouvelle section « Fusion RGB ↔ profondeur » ; **réécrire le
  dernier paragraphe de `### Colorisation`**, qui affirme que le nuage n'est pas
  recalé *et* parle d'une image 16:9 alors que le flux est **1280×1024, soit 5:4**
  (deux affirmations périmées dans la même phrase) ; étendre « Tester sans aucune
  caméra » avec le mode rejeu ; ajouter les variables d'environnement ; référencer
  ce document dans « Autres documents ».
- `ROADMAP.md` — marquer la ligne « Calibration RGB ↔ profondeur » ; **corriger
  « ça devient une transformation purement frontend »**, presque vrai et trompeur
  (la transformation est frontend, mais l'artefact, la résolution qui le rend
  interprétable, la validation de série et le rechargement à chaud sont des
  devoirs backend) ; ajouter une ligne « assistant d'étalonnage » et une ligne
  P1 « améliorer la couverture d'étalonnage » (55,9 % radial, 1 cellule sur 9 —
  un défaut chiffré, pas une intuition).
