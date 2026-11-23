# Enregistrer les capteurs une fois, les rejouer indéfiniment

Enregistrer les capteurs BRUTS pendant une fenêtre matérielle, puis rejouer ces
données à travers **exactement les mêmes pipelines**. `depth_link.py`,
`server.py` et tout le frontend ne sont **pas modifiés** : seul l'objet de
capture terminal est échangé.

**Ce que ça débloque, et qui est la vraie raison** : les caméras GigE Vision
s'ouvrent en accès **exclusif par périphérique**. Même branchées, elles ne
servent qu'une personne à la fois. Le rejeu supprime cette contention — N
personnes travaillent en parallèle, sur des postes **sans SDK Basler**.

**Ce que le rejeu ne remplacera jamais** : pas de latence GVCP, pas de perte de
paquets, pas de boucle de rétroaction exposition/gain, pas de dérive thermique,
`_assert_geometry_unchanged()` ne se déclenchera jamais. Le rejeu valide **le
pipeline et les pixels**, jamais **l'interaction avec le périphérique**.

---

## 1. Démarrage rapide

### Rejouer (aucune caméra, aucun SDK)

Trois terminaux, `REPLAY_DIR` pointant sur un répertoire de session :

```powershell
# 1. serveur (inchangé)
$env:WEBRTC_PORT="8110"; .venv\Scripts\python.exe server.py

# 2. profondeur → /ws/depth → nuage de points
$env:DEPTH_BACKEND="recording"; $env:REPLAY_DIR="recordings\20260915-141207-marche-cible-1m"
$env:WEBRTC_PORT="8110"; .venv\Scripts\python.exe depth_publisher.py

# 3. vidéo → ffmpeg → MediaMTX → WHEP   (mediamtx doit tourner)
$env:WEBRTC_CAMERA_BACKEND="replay"; $env:REPLAY_DIR="recordings\20260915-141207-marche-cible-1m"
$env:WEBRTC_PORT="8110"; .venv\Scripts\python.exe mediamtx_publisher.py
```

Puis `http://localhost:8110`, en **allumant le toggle nuage de points** — rien
n'est émis tant que personne n'est abonné, c'est voulu (voir `depth_link.py`).

Les deux processus sont **verrouillés en phase sans se parler** (§4), donc
l'ordre et le moment de leur démarrage n'ont aucune importance.

Le chemin profondeur ne demande **pas** `mediamtx` : `/ws/depth` est servi par
`server.py` en aiohttp pur. Sur un poste sans le binaire MediaMTX, les
terminaux 1 et 2 suffisent pour travailler sur le nuage de points et la fusion.

### Fabriquer une session factice (aucune caméra, aucun enregistrement)

Rien à mettre dans `REPLAY_DIR` ? `fake_session.py` en écrit une :

```bash
python fake_session.py                     # ~6 s dans recordings/fake_<paire>_<date>
FAKE_SECONDS=20 FAKE_PAIR=3 python fake_session.py
```

Elle passe par `record_session.record()` — donc même manifeste, même index,
mêmes CRC, même copie d'étalonnage — et se rejoue par les commandes ci-dessus,
qui sont imprimées à la fin toutes prêtes. Sa profondeur est le **plan de la
mire** reconstruit par `solvePnP` (le même que `DEPTH_BACKEND=fixture`) et sa
piste couleur est le `color_<paire>.png` de la **même paire** : au rejeu, le
nuage doit donc retomber sur la mire photographiée, et le panneau caméra
répondre comme devant du matériel.

Ce qu'elle ne remplace pas : le bruit ToF réel, le mouvement, les modes d'échec
du suivi (§8). Le manifeste porte un bloc `fake` pour qu'on ne puisse pas la
confondre avec une capture, et le nom du répertoire commence par `fake_`.

| variable | défaut | rôle |
|---|---|---|
| `FAKE_SECONDS` | `6` | durée |
| `FAKE_PAIR` | `FUSION_REPLAY_PAIR` sinon `0` | paire mire/couleur de `camera_utils/ColorAndDepthFusion` |
| `FAKE_DIR` | `RECORD_DIR` | où écrire |
| `FAKE_RGB_FPS` / `FAKE_DEPTH_FPS` | `30` / `20` | cadences annoncées et respectées |
| `FAKE_RGB_CODEC` | `auto` | `ffv1` si un ffmpeg est trouvé, sinon `raw` (rejouable sans ffmpeg, mais ~3,9 Mo par frame) |
| `FAKE_BANNER` | `1` | bandeau d'horodatage brûlé dans la bande basse de l'image |

> Le bandeau est le **seul** contenu qui bouge : la scène reste immobile, sans
> quoi la couleur et la profondeur cesseraient de décrire la même géométrie et
> la session perdrait la seule chose qu'elle prouve.

### Enregistrer (caméras branchées)

```bash
RECORD_SELFTEST=1 python record_session.py                    # débit, sans caméra
RECORD_NOTE="marche cible 1 m" python record_session.py       # un plan de 20 s
python verify_recording.py recordings/20260915-*              # VÉRIFIER TOUT DE SUITE
```

⚠️ **Mutuellement exclusif** avec `mediamtx_publisher.py` en backend
`basler`/`blaze` et avec `depth_publisher.py` — les arrêter d'abord.

---

## 2. Format sur disque

```
recordings/20260915-141207-marche-cible-1m/
  session.json          manifeste (durée globale, cadences, pertes, serials, sha256)
  rgb.mkv               FFV1 sans perte, tout-intra    (ou rgb.bgr24 si codec=raw)
  rgb.idx               index, 32 o par frame
  depth.u16             uint16 little-endian brut, row-major, frame-major
  depth.idx
  state_rgb.json        describe() verbatim + géométrie
  state_depth.json      describe() verbatim + intrinsèques
  calibration_*.xml     étalonnage EN VIGUEUR, copié, sha256 au manifeste
  capture_metadata.json copie
  preview_rgb.jpg / preview_depth.png     (RECORD_PREVIEW=1)
```

`recordings/`, `*.u16`, `*.idx`, `*.mkv`, `*.bgr24` sont dans `.gitignore` :
~1,3 Go par plan de 20 s, jamais versionnés.

### Profondeur : brut, jamais compressé

`Scan3dCoordinateScale = 0.15259` → **un LSB vaut 0,15 mm**. Aucun schéma avec
perte ne mérite ce risque. Et le brut permet `numpy.memmap` : accès O(1) à
n'importe quelle frame, décodage nul, donc bouclage et positionnement gratuits.

### RGB : FFV1 sans perte

Écrit en **`bgr0`** — du BGR 8 bits plus un octet de bourrage : aucun
sous-échantillonnage, aucune quantification, aller-retour exact depuis `bgr24`.
**Mesuré bit-exact sur du bruit aléatoire** (le pire cas d'un codec) par
`test_bit_exact_rgb`.

> ⚠️ **Piège coûteux, déjà payé.** L'encodeur ffv1 n'accepte le planaire GBR
> qu'à partir de **9 bits** (`gbrp9le`, `gbrp10le`, …) : le 8 bits n'est pas
> dans sa liste. Demander `-pix_fmt gbrp` ne lève **aucune erreur** — ffmpeg
> substitue en silence un format supporté, et l'avertissement est invisible sous
> `-loglevel error`. Il avait choisi `bgr0`, donc l'aller-retour restait
> bit-exact — **par chance, pas par garantie** : un autre ffmpeg pourrait
> retenir `yuv444p`, dont la conversion depuis du RGB arrondit. D'où trois
> mesures : `bgr0` demandé explicitement, `-loglevel warning` pour que la
> substitution apparaisse dans `ffmpeg_record.log`, et
> `test_pix_fmt_is_a_lossless_one` qui interroge le fichier produit par
> `ffprobe` et **nomme la cause** au lieu de dire seulement « les pixels
> diffèrent ».

Le sans-perte est requis parce qu'une régression de **tracker** doit être
déterministe — un ré-encodage avec perte changerait sa sortie. Pour tout ce qui
n'est ni tracker ni fusion pixel-exacte (HUD, télémétrie, plomberie WHEP), un
dérivé H.264 CRF-18 est indiscernable et ~35× plus petit : c'est la version à
faire circuler.

### L'index, et pourquoi il n'a pas de compteur de frames

```
en-tête : "<4sHH"    b"RIDX", version, record_size            (8 o)
enreg.  : "<IdQIII"  seq, t_wall_ms, offset, nbytes, flags, crc32   (32 o)
```

Le nombre de frames se **déduit** de la taille du fichier, recoupé avec celle
des données. Un Ctrl-C, un disque plein ou une coupure laissent donc un
enregistrement **valide et rejouable** — stocker un compteur ferait du seul
champ écrit en dernier le champ critique, exactement celui qu'une interruption
perd. Vérifié par `test_truncated_index_is_usable`.

`t_wall_ms` est `time.time()*1000`, **la même horloge et la même base** que
`BlazeCameraCapture._latest_range_ts_ms`, `latency_overlay.draw_timestamp` et
`/time`. Les index des deux capteurs vivent dans cette unique horloge, et
**c'est tout le mécanisme de corrélation inter-capteurs** : aucun déclencheur
câblé, aucune hypothèse de cadences égales.

`crc32` porte sur les octets remis à l'écrivain, donc **avant** l'encodage
FFV1. C'est le champ le plus précieux du format : il transforme « FFV1 est sans
perte » d'une affirmation en un fait vérifiable frame par frame, **sur place,
avant que le matériel ne reparte**.

---

## 3. Débit et espace disque

| | RGB 1280×1024@30 | Profondeur 640×480@20 |
|---|---|---|
| Brut | **118 Mo/s** | **12,3 Mo/s** |
| Après FFV1 (~2,2× réel) | ~54 Mo/s | — (non compressé) |
| Par plan de 20 s | ~1,07 Go | ~246 Mo |

Session complète du plan de tournage (§6) : **~30 Go**. Prévoir **≥ 80 Go
libres**, plus un disque externe pour la seconde copie. `record_session.py`
refuse de démarrer sous 2× l'estimation.

### `RECORD_SELFTEST=1` : deux chiffres, et pourquoi

Le coût de FFV1 dépend fortement du contenu. L'auto-test mesure donc :

- sur une frame **structurée** (dégradés + forme franche) = ce à quoi
  s'attendre le jour J. **C'est ce chiffre qui décide du verdict.**
- sur du **bruit incompressible** = le plancher absolu.

Mesuré sur un poste de développement Windows (NVMe) : **995 Mo/s** en réaliste
(marge 8,4×), **118 Mo/s** au plancher (marge 1,00×), profondeur 1567 Mo/s
(marge 128×). Un plancher à 1,00× n'est pas une raison de renoncer, seulement
de savoir qu'une scène très texturée (feuillage, gravier, mire fine) laissera
peu de marge — à surveiller sur la ligne de statistiques.

**À relancer sur le Jetson dès le transfert** : c'est le **risque n°1** de la
journée de capture, et il se mesure sans aucune caméra. La procédure complète
côté Jetson — pré-vol, lecture du verdict, replis, bloc à rapporter — est dans
[`AUTOTEST_JETSON.md`](AUTOTEST_JETSON.md). Replis, dans l'ordre :
`RECORD_RGB_FPS=15` → plans plus courts → `RECORD_SENSORS=depth` pour les plans
où le RGB n'est pas le sujet → `RECORD_CRC=0` en dernier recours (on perd la
preuve du sans-perte).

---

## 4. Horloge, phase, bouclage

`pos = ancre → (now_ms − ancre) × vitesse (mod durée)`, la durée étant celle de
la **session** lue au manifeste. La position est donc une **fonction pure de
l'horloge murale absolue**, ce qui achète :

- les deux processus de rejeu restent **en phase sans IPC**, sans fichier
  partagé, sans barrière de démarrage — le décalage RGB↔profondeur enregistré
  est reproduit tel quel ;
- le redémarrage est **gratuit et idempotent** : repli d'encodeur matériel,
  `_prime_and_check` qui brûle des frames, crash-relance du publisher,
  rechargement de navigateur — rien ne décale la phase ;
- démarrer le publisher de profondeur 30 s après celui de la vidéo tombe au
  milieu du clip, **en phase**.

`REPLAY_SPEED ≠ 1.0` casse le verrouillage si les deux processus ne portent pas
la même valeur : bouton de débogage, pas réglage de production.

**Gigue** : le thread lecteur dort jusqu'aux écarts `t_wall_ms` enregistrés, pas
sur une période nominale. Vraie cadence, vraie gigue, vrais blocages
occasionnels de la blaze.

**`ts_ms` est rebasé** sur l'heure murale courante. Émettre l'époque d'origine
afficherait au navigateur une latence de plusieurs mois. Mesuré de bout en bout
à travers `DepthLink` + `server.py` : **17 à 55 ms à la réception**, soit une
latence de sous-période, comme avec une vraie caméra.

**Horodatage en pixels** : `draw_timestamp` est appelé par la boucle du
publisher avec `time.time()` et ignore tout du rejeu — la télémétrie
latence/FPS fonctionne donc sans aucune modification. Les frames enregistrées
portent *aussi* la bande d'origine gravée en `(20,90)`-`(692,118)` ;
`draw_timestamp` réécrit exactement ce rectangle, donc elle est **remplacée**,
pas composée. Vérifié : l'horodatage se relit correctement après encodage
H.264.

---

## 5. Vérifier

`verify_recording.py` ne demande aucune caméra et contrôle :

1. concordance manifeste / index / données, et **qui** a été tronqué ;
2. monotonie de `seq` et des horodatages, cadence, **histogramme de gigue**,
   écarts > 2× la médiane, frames marquées `GAP_BEFORE` ;
3. **`crc32` de CHAQUE frame** — profondeur par memmap, RGB en décodant tout le
   FFV1. C'est la preuve du sans-perte, et le contrôle qui mérite le plus de
   tourner pendant que les caméras sont branchées ;
4. sémantique profondeur : `uint16`, % de pixels valides, portée vs bornes
   annoncées, alerte si le plan est > 95 % invalide (un plan qui semblait bon
   sur l'aperçu mais ne vaut rien) ;
5. **corrélation profondeur↔RGB** : écart médian vs période de frame RGB ;
6. **le numéro de série blaze concorde-t-il avec l'étalonnage copié** — c'est-à-dire :
   le rejeu annoncera-t-il `fusion.status: "ok"` plutôt que `"mismatch"` ?
   Constaté ici en une seconde, plutôt qu'une semaine plus tard.

Code de sortie non nul dès la première erreur, et rapport écrit dans
`verify_<session>.txt`.

> Le nom de fichier d'étalonnage est
> `calibration_<serialBlaze>_<serialCouleur>.xml` — **la blaze en premier**.
> C'est l'ordre que suppose `fusion_calibration.discover_path` (son préfixe de
> sélection est `"calibration_" + blaze_serial + "_"`) et que confirme
> `capture_metadata.json` (`blaze_serial_number: 25579706` pour
> `calibration_25579706_22474043.xml`).

### Tests sans matériel

```bash
.venv/Scripts/python.exe -m unittest tests.test_sensor_recording -v      # 54 tests, ~8 s
```

Le test central, `TestRoundTrip.test_bit_exact_*`, enregistre des sources
synthétiques injectées, rejoue par les **vraies** classes de rejeu et exige
l'égalité bit-à-bit — il couvre donc d'un coup l'écrivain, l'index, FFV1, le
décodeur et l'ordonnanceur. C'est la raison pour laquelle `record()` prend ses
sources par injection.

`TestNoPypylonForReplay` vérifie qu'aucun import de pypylon ne se glisse dans le
chemin de rejeu : sans ça, un poste sans SDK Basler ne pourrait plus rien
lancer, et c'est précisément le poste que cette fonctionnalité doit servir.

---

## 6. Journée de capture

### Mise en place (~20 min)

Monter les deux caméras **rigidement** et ne plus les toucher. Réseau selon
`README.md` et `camera_utils/setup_camera_network.sh`. `RECORD_SELFTEST=1`.
Lancer la pile **normale**, cadrer la scène, régler l'exposition dans le vrai
HUD, **noter les valeurs**. Échiquier jeu #1.

> Puis arrêter le publisher et démarrer l'enregistreur — et **vérifier que la
> caméra conserve les valeurs GenICam à travers la fermeture/réouverture**. Elle
> devrait : `BaslerCameraCapture` n'émet jamais de `UserSetLoad`, les valeurs
> vivent en RAM du périphérique jusqu'à coupure d'alimentation, et
> `_capture_defaults` photographie ce qu'il trouve à l'ouverture. Si c'est faux,
> l'exposition doit passer par `RECORD_RGB_PARAMS` — **à trancher dans les cinq
> premières minutes, pas les dernières.**

### Plan de tournage

| # | Plan | Capteurs | Durée | Pourquoi il existe |
|---|---|---|---|---|
| 1 | Échiquier (début) | `capture_images.py` | — | Extrinsèque de référence ; géométrie du rig à t=0 |
| 2 | Scène vide statique | deux | 30 s | Plancher de bruit du ToF — la référence de tous les autres plans |
| 3 | Cible à 0,5 / 1 / 2 / 4 m, au ruban | deux | 4×15 s | Vérité terrain : `scale_mm`, déprojection, `unprojectCell` |
| 4 | Personne marchant G→D, puis vers la caméra | deux | 2×20 s | Ciblage ; profondeur sur un corps en mouvement |
| 5 | La vraie cible, à la main, 3 distances, lent puis rapide | deux | 3×20 s | **Corpus de régression du tracker** — les plans à plus forte valeur |
| 6 | Deux cibles qui se croisent / occlusion | deux | 20 s | Modes d'échec du tracker, impossibles en synthétique |
| 7 | Mur sans texture + sombre + spéculaire | deux | 20 s | Les cas `invalid_raw = 0` ; gestion des trous du nuage |
| 8 | Contre-jour, 3 expositions via `RECORD_RGB_PARAMS` | rgb | 3×10 s | Panneau caméra ; extrêmes d'exposition |
| 9 | Balayage ToF : exposition 1000/500/250 µs ; outlier+ambiguity on/off | profondeur | 5×10 s | Rend **reproductibles** les couvertures 28 → 40 → 44 % citées dans `blaze_camera.py` |
| 10 | Trois composantes (Range+Intensity+Confidence), RGB en pause | profondeur | 10 s | Filtrage par confiance, suivi IR, re-étalonner depuis les enregistrements |
| 11 | Chronomètre physique dans le cadre + main qui bouge | deux | 20 s | Contrôle indépendant de la latence et du flou |
| 12 | Balayage gimbal pan/tilt | deux | 20 s | HUD sous égo-mouvement |
| 13 | **Long plan de fond** — la scène « typique » | deux | 3 min | Le clip qu'on laisse boucler toute la journée |
| 14 | Échiquier (fin) | `capture_images.py` | — | Prouve que le rig n'a pas bougé — avant de débrancher |

Le plan 10 exige `RECORD_BLAZE_COMPONENTS=Range,Intensity,Confidence` et
`RECORD_SENSORS=depth`. Les trois composantes coûtent ~295 Mbit/s sur le fil, en
plus des ~314 Mbit/s du RGB : jouable sur deux NIC séparées, coup de dé à
travers un seul port de switch — d'où le RGB en pause. **`Intensity` est ce dont
`capture_images.py` a besoin**, donc ce sans quoi on ne pourrait pas
re-étalonner depuis les enregistrements.

### Checklist, matériel encore branché

- [ ] `RECORD_SELFTEST=1` au vert sur **ce** Jetson et **ce** disque
- [ ] Espace libre ≥ 2× l'estimation, revérifié tous les 3 plans
- [ ] Serials, packet size, topologie réseau, jumbo on/off dans `RECORD_NOTE`
      **et** sur un carnet papier
- [ ] Persistance des valeurs GenICam à travers la fermeture/réouverture (ci-dessus)
- [ ] `verify_recording.py` sur **chaque** plan, immédiatement, avant de
      déplacer la scène : zéro CRC en erreur, zéro perte, cadence à 5 % du nominal
- [ ] **Après le plan 5** : rejouer un plan complet à travers la vraie pile, sur
      place. Vidéo à la bonne vitesse, télémétrie peuplée, nuage de points
      présent, `fusion.status = "ok"`, panneaux caméra et ToF aux vraies bornes.
      **Si quoi que ce soit échoue, on peut encore ré-enregistrer.**
- [ ] Capture d'écran du HUD en live **et** en rejeu, même scène
- [ ] Échiquier au **début et à la fin**, `calibration.py` sur les deux jeux,
      comparaison au XML en vigueur. **C'est le seul moyen de prouver que le rig
      n'a pas bougé** ; s'il a bougé, l'extrinsèque de chaque plan est suspecte
- [ ] Distances au ruban inscrites dans `RECORD_NOTE`
- [ ] **Copier chaque session sur un second disque physique avant de débrancher**

### Distribuer à l'équipe

Les masters sans perte restent sur un disque ou un partage. Un « dev pack » de 5
plans représentatifs (~6,6 Go, une clé USB) suffit au travail quotidien. Un
poste de dev n'a besoin **ni de pypylon ni du SDK Basler**.

---

## 7. Variables d'environnement

### Enregistrement

| variable | défaut | rôle |
|---|---|---|
| `RECORD_DIR` | `<racine>/recordings` | racine des sessions |
| `RECORD_NOTE` | *(vide)* | note libre → nom du répertoire **et** manifeste |
| `RECORD_SECONDS` | `20` | assez long pour du mouvement réel, assez court pour qu'un mauvais plan coûte 1,3 Go |
| `RECORD_SENSORS` | `rgb,depth` | capteurs à enregistrer |
| `RECORD_RGB_CODEC` | `ffv1` | `raw` = repli non compressé (118 Mo/s) |
| `RECORD_RGB_FPS` | *(cadence caméra)* | premier repli si le débit ne suit pas |
| `RECORD_CRC` | `1` | `0` = pas de preuve du sans-perte. Dernier recours |
| `RECORD_PREVIEW` | `0` | écrit `preview_rgb.jpg` / `preview_depth.png` |
| `RECORD_SELFTEST` | `0` | mesure le débit, **aucune caméra touchée** |
| `RECORD_BLAZE_COMPONENTS` | `Range` | `Range,Intensity,Confidence` pour le plan 10 |
| `RECORD_RGB_PARAMS` / `RECORD_TOF_PARAMS` | *(vide)* | JSON appliqué avant le plan (balayages d'exposition) |
| `RECORD_POLL_HZ` | `60` | sondage, au-dessus des deux cadences |
| `RECORD_QUEUE` | `8` | profondeur de file par capteur ; pleine = perte comptée, jamais de mémoire qui croît |

Réutilisées telles quelles : `WEBRTC_BASLER_SERIAL`, `WEBRTC_BLAZE_SERIAL`,
`WEBRTC_BASLER_PACKET_SIZE`, `WEBRTC_CAMERA_WIDTH/HEIGHT/FPS`,
`FUSION_CALIB_FILE`, `FUSION_CALIB_DIR`.

### Rejeu

| variable | défaut | rôle |
|---|---|---|
| `REPLAY_DIR` | *(vide)* | répertoire de session — **requis** |
| `REPLAY_LOOP` | `1` | `0` = s'arrête sur la dernière frame |
| `REPLAY_SPEED` | `1.0` | débogage ; casse la phase si les deux processus diffèrent |
| `REPLAY_START_MS` | `0` | démarrer au moment intéressant |
| `REPLAY_ANCHOR_MS` | `0` | origine de la phase ; `0` = époque absolue |
| `REPLAY_ACCEPT_PARAMS` | `0` | `1` = mode écho, pour développer l'UI optimiste du panneau |
| `WEBRTC_CAMERA_BACKEND=replay` | — | source vidéo rejouée |
| `DEPTH_BACKEND` | `blaze` | `recording` (rejeu réel) ou `fixture` (plan synthétique) |

---

## 8. Quel rejeu pour quelle question

| Question | Outil | Pourquoi |
|---|---|---|
| Le recalage est-il **mathématiquement juste** ? | `DEPTH_BACKEND=fixture` (`depth_replay.py`) | La mire est un plan et `solvePnP` en donne la pose exacte : le critère est **binaire et prouvable**. Un enregistrement ne peut pas trancher ça. |
| Le système se comporte-t-il **comme sur du réel** ? | `DEPTH_BACKEND=recording` | Vrai bruit ToF, vraie structure des pixels invalides, vrai mouvement, vraie phase inter-capteurs. |
| Le **pipeline entier** tourne-t-il sans matériel ? | `fake_session.py`, puis `DEPTH_BACKEND=recording` | La seule option qui exerce enregistrement, manifeste, index, décodage, phase ET panneaux, tout en gardant un recalage prouvable. |
| La **plomberie** tient-elle ? | `WEBRTC_CAMERA_BACKEND=testpattern` | Zéro dépendance, zéro fichier. |
| Le **matériel** se comporte-t-il bien ? | Aucun rejeu | GVCP, perte de paquets, exclusivité, thermique : rien de tout ça n'est simulé, et ça ne le sera pas. |

Les quatre premiers coexistent délibérément et ne se remplacent pas.

---

## 9. Fichiers

| fichier | rôle |
|---|---|
| `sensor_recording.py` | **définition unique du format**, importée par les trois autres : écrivains, index, décodeurs, manifeste, auto-test |
| `record_session.py` | enregistreur un-processus deux-caméras ; `record()` prend ses sources par injection |
| `replay_capture.py` | `RecordedVideoCapture` (contrat `cv2.VideoCapture`), `RecordedRangeCapture` (contrat `DepthLink`) |
| `verify_recording.py` | vérification, sans caméra |
| `fake_session.py` | fabrique une session FACTICE géométriquement vraie, sans caméra |
| `test_sensor_recording.py` | 54 tests, sans caméra |

**Modifiés depuis** (session factice) : `sensor_recording.py`
(`Recording.raw_video_frames`), `verify_recording.py` (vérification d'une piste
`raw` sans ffmpeg), `replay_capture.py` (réutilise le memmap partagé).

**Modifiés** : `mediamtx_publisher.py` (backend `replay`, `_actual_dimensions`
duck-typé, `_actual_fps`, `camera_capable` en `hasattr`, imports pypylon
différés), `blaze_camera.py` (`components=`, `width`/`height`),
`basler_camera.py` (`read_latest()`), `depth_publisher.py` (`DEPTH_BACKEND`),
`.gitignore`.

**Non modifiés, délibérément** : `depth_link.py`, `server.py`,
`depth_replay.py`, `plane_depth.py`, `capture_images.py`, tout `frontend/`.

---

## 10. Pièges à ne pas repayer

- **Rien n'est émis sans abonné.** Un rejeu de profondeur « qui ne fait rien »
  est presque toujours un toggle « nuage de points » resté éteint.
- **Un seul `depth_source` côté serveur.** `depth_publisher.py` en `blaze`, en
  `recording` et `depth_replay.py` sont mutuellement exclusifs ; le second
  annoncé fait journaliser « Second publisher profondeur annoncé ».
- **`_published_index` ≠ position du décodeur.** Les avoir confondus faisait
  annoncer une frame que l'appelant ne pouvait pas encore lire. Deux champs
  distincts dans `replay_capture.py`, et c'est volontaire.
- **Le compteur RGB est lu sous le même verrou que la frame.** Sonder
  `frame_count` puis appeler `read()` créerait une course qui horodaterait des
  doublons comme des mesures distinctes — d'où `read_latest()`.
- **`RECORD_SELFTEST` sur du bruit seul est trompeur.** Il donnerait un verdict
  qui condamne des machines parfaitement capables. Deux chiffres, verdict sur le
  réaliste.
- **Le rejeu est en lecture seule par défaut.** Bouger un curseur d'exposition
  ne peut pas changer les pixels. Les nœuds sont grisés et le modèle suffixé
  `" (rejeu)"` plutôt que d'avaler l'écriture en silence.
- **Le repli `codec: "raw"` n'a pas de décodeur.** `verify_recording` le lisait
  par `video_reader`, donc en lançant un ffmpeg pour des pixels déjà à plat : il
  échouait tout court sur la machine sans ffmpeg, celle-là même que ce repli
  sert. Désormais `Recording.raw_video_frames()`, memmap, partagée avec
  `RecordedVideoCapture`.
- **`os.path.exists("ffmpeg")` ne dit PAS que `Popen` le trouvera.** Sur un nom
  nu, `Popen` cherche dans le `PATH` et pas dans le répertoire courant — or il y
  a un `./ffmpeg` à la racine du dépôt. Tester la disponibilité d'un binaire se
  fait avec `shutil.which`, et `test_pix_fmt_is_a_lossless_one` cherche son
  `ffprobe` **à côté** du ffmpeg retenu avant de se rabattre sur le `PATH`.

---

## 11. Reste à faire

- **Badge `REJEU` dans le HUD** et **contrôle de positionnement** : le
  positionnement est déjà gratuit côté profondeur (memmap + `searchsorted`) et
  peu coûteux côté RGB (`-ss` sur du tout-intra), mais l'exposer demande un
  canal de contrôle et un changement frontend — donc une mise à jour du
  styleguide (`frontend/CLAUDE.md`). `REPLAY_START_MS` couvre le cas à 90 %.
- **Dérivés H.264** pour la circulation, et un `recordings/README.md` généré
  (index des plans).
- **Archivage FFV1 `gray16le`** de `depth.u16` (~3×), conditionné à la
  vérification CRC.
- **Vérifier `RECORD_SELFTEST` sur le Jetson** — non fait, et c'est le risque
  n°1.
