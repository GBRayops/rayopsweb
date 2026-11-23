# Caler l'échelle du nuage ToF sur le flux couleur même sans fusion

## Contexte

Sur la Jetson, le nuage de points paraît **plus petit que l'image RGB**. Ce n'est
pas un défaut de géométrie : le frontend lit `fx`/`cx`/`cy` dans l'en-tête de
chaque frame ([depthFrame.ts:89-91](../frontend/src/lib/depthFrame.ts#L89-L91),
[:204](../frontend/src/lib/depthFrame.ts#L204)), donc la blaze-102 branchée
(41992878) est déprojetée avec ses propres intrinsèques. Rien n'est codé en dur
pour la blaze-101.

La cause est une **conséquence non voulue du refus de fusion**. L'artefact
disponible est celui de la blaze 25579706 : `fusion.status = "mismatch"`, et
[solveFusion](../frontend/src/lib/fusionCalibration.ts#L527-L539) sort en refus
**avant même de lire les intrinsèques**. Du coup
[PointCloudOverlay3D.tsx:97-98](../frontend/src/components/PointCloudOverlay3D.tsx#L97-L98)
pose `scaleMatch = null`, et
[OverlayCamera.tsx:53-54](../frontend/src/components/OverlayCamera.tsx#L53-L54)
retombe sur le champ natif du capteur (50,2°) au lieu du champ effectif du flux.
Rapport de taille **1,6474 / A** (A = aspect de l'écran), soit **0,84×** sur un
3837×1956 — le chiffre que verrouille déjà
[tofFraming.test.ts:49](../frontend/src/lib/tofFraming.test.ts#L49).

**Le constat qui débloque tout** : `scaleMatchedFovDeg` n'a besoin que du `fy` de
la caméra **COULEUR** et de la taille du flux. Ni de l'extrinsèque, ni des
intrinsèques blaze. Or le `mismatch` porte sur la série de la **blaze**. La
caméra couleur (22474043) est inchangée, objectif compris — confirmé par
l'utilisateur, et cohérent avec l'absence de l'avertissement
`color_serial_mismatch` dans le HUD. On refuse donc aujourd'hui l'échelle pour
une raison qui ne la concerne pas.

**Résultat visé** : en mode INACTIF, avec un étalonnage `mismatch`, le nuage
occupe la même étendue apparente que la vidéo. Le recalage, lui, reste refusé —
l'extrinsèque d'un autre montage produit un alignement plausible et faux.

## Décision : séparer « échelle » et « recalage »

Ce sont deux questions distinctes, et le code les confond aujourd'hui en une
seule (`solve.ok`) :

| Question | Ce qu'elle exige | Statuts qui l'autorisent |
|---|---|---|
| **Échelle** — quelle étendue angulaire le flux couleur couvre-t-il ? | `color.fx/fy` + taille du flux + série couleur concordante | `ok` **et `mismatch`** |
| **Recalage** — où chaque point ToF tombe-t-il dans l'image ? | tout ce qui précède **+ extrinsèque + intrinsèques blaze concordantes** | `ok` seul |

La distorsion (`dist_model`) ne conditionne que le recalage : elle n'entre pas
dans le calcul d'étendue, donc `unsupported_model` ne doit pas bloquer l'échelle.

## Implémentation

### 1. `frontend/src/lib/fusionCalibration.ts`

- **Extraire** le bloc de mise à l'échelle des intrinsèques
  ([:562-609](../frontend/src/lib/fusionCalibration.ts#L562-L609), le
  « recadrage puis échelle » de §1.1 avec ses refus `offset_unknown` /
  `aspect_mismatch`) en `scaleColorIntrinsics(color, stream, videoWidth,
  videoHeight)` → `{ ok, scale, offsetX, offsetY } | refus`. C'est la seule
  logique subtile du fichier ; elle doit rester **une** implémentation.
- **Nouveau type étroit** `ColorFraming { fx; fy; videoWidth; videoHeight }` —
  délibérément sans `r`, sans `t`, sans distorsion. On ne peut donc pas en
  fabriquer un projecteur de shader : le découplage est tenu par le **type**,
  pas par la discipline de l'appelant.
- **Nouvelle fonction** `solveColorFraming({ fusion, videoWidth, videoHeight })`
  → `{ ok: true; framing } | { ok: false; reason; detail }`. Accepte
  `status ∈ {ok, mismatch}` ; refuse `degraded` (taille d'étalonnage inconnue,
  donc intrinsèques ininterprétables), `missing`/`unreadable`/`disabled`, et
  refuse si `warnings` contient `color_serial_mismatch` — dans ce cas les
  intrinsèques couleur appartiennent peut-être à une autre caméra, et
  « refuser plutôt que deviner » s'applique à l'échelle comme au recalage.
  Ajouter `color_serial` à `FusionRefusal`.
- `solveFusion` **garde exactement son ordre de refus actuel** (les tests
  existants en dépendent) et délègue seulement à `scaleColorIntrinsics`.

### 2. `frontend/src/lib/tofFraming.ts`

- Élargir `visibleTanSpan`, `scaleMatchedFovDeg` et `tofFieldFraction` pour
  prendre `ColorFraming` au lieu de `FusionProjector` — un `FusionProjector`
  reste assignable structurellement, donc aucun appelant ne change.
  `unregisteredOffsetMm` **reste sur `FusionProjector`** : elle lit `t`.
- Ajouter `framingCaption(fovXDeg, fovYDeg, mode, offsetMm)` — pure et testable —
  qui produit les trois variantes d'étiquette (voir §4).

### 3. `useFusionState.ts` / `FusionContext.ts`

Exposer `framing` (le mémo de `solveColorFraming`) à côté de `solve`. Ne pas
toucher à `active`, qui doit rester `mode !== 'off' && solve.ok`.

### 4. `PointCloudOverlay3D.tsx` + `OverlayCamera.tsx`

- `scaleMatch` devient `!projector && depth?.sourcePresent ? framing : null`.
- `OverlayCamera.scaleMatch` est retypé `ColorFraming | null`.
- **L'étiquette du cadre, trois cas** ([:159-162](../frontend/src/components/PointCloudOverlay3D.tsx#L159-L162)) :
  - étalonnage `ok`, fusion coupée → `· ÉCHELLE DU FLUX · NON RECALÉ ~50 mm` *(inchangé)*
  - étalonnage `mismatch` → `· ÉCHELLE DU FLUX · NON RECALÉ` — **sans le chiffre
    en mm**. Cette base stéréo est celle d'un autre montage ; l'afficher serait
    la seule affirmation fausse de tout l'écran.
  - pas de cadrage exploitable → `· ÉCHELLE PROPRE AU CAPTEUR` *(inchangé)*
- Conséquence voulue : le cadre pointillé du champ ToF
  ([:99-102](../frontend/src/components/PointCloudOverlay3D.tsx#L99-L102)), aujourd'hui
  absent en `mismatch`, réapparaît et montre où le champ ToF tombe dans la vidéo.

### 5. `panels/FusionPanel.tsx`

Le bandeau rouge « ÉTALONNAGE D'UN AUTRE MONTAGE » reste. Y ajouter une ligne :
l'échelle du flux est néanmoins calée sur les intrinsèques couleur, qui sont
valides ; seul le recalage est refusé. Sans cette phrase, l'opérateur verra la
taille se corriger et croira la fusion partiellement active.

## Tests

- `fusionCalibration.test.ts` — `solveColorFraming` : accepte `mismatch` ;
  rend **exactement** les mêmes `fx`/`fy` que `solveFusion` sur un bloc `ok`
  (c'est ce qui garantit que le découplage ne déplace aucun nombre) ; refuse
  `degraded` / `missing` / `unreadable` / `disabled` ; refuse sur
  `color_serial_mismatch` ; accepte malgré un `dist_model` inconnu.
- `tofFraming.test.ts` — `scaleMatchedFovDeg` rend la même valeur depuis un
  `ColorFraming` et depuis le `FusionProjector` complet de la fixture ;
  `framingCaption` omet les mm en mode `mismatch` et les porte en mode `ok`.
- Vérifier que les tests existants (0,840×, 1,6474/A, saturation à A < 1,25)
  passent **inchangés** : ils décrivent le repli capteur, qui subsiste quand
  aucun cadrage n'est exploitable.

## Devoir de guide de design (`frontend/CLAUDE.md`, même changement)

- `styleguide/sections/PointCloud.tsx` [:158](../frontend/src/styleguide/sections/PointCloud.tsx#L158)
  et [:164](../frontend/src/styleguide/sections/PointCloud.tsx#L164) — trois lignes
  au lieu de deux, avec la variante sans millimètres.
- `styleguide/sections/LangageHud.tsx` [:203](../frontend/src/styleguide/sections/LangageHud.tsx#L203).
- `styleguide/sections/States.tsx` — l'état « ÉTALONNAGE D'UN AUTRE MONTAGE » dit
  aujourd'hui « projection REFUSÉE » ; préciser que le recalage seul l'est.
- `CALIBRATION.md` §2 — le paragraphe
  [:187-188](CALIBRATION.md#L187) affirme « Sans étalonnage exploitable les
  intrinsèques couleur sont inconnues, donc l'échelle du flux l'est aussi ».
  C'est précisément ce que ce changement rend faux : le réécrire.

## Vérification

**Sans matériel** : `cd frontend && npm test && npm run build && npm run lint`.

**Sur la Jetson**, critère d'acceptation visuel :

1. le cadre ToF passe de « ÉCHELLE PROPRE AU CAPTEUR » à
   « ÉCHELLE DU FLUX · NON RECALÉ », et le rectangle pointillé apparaît ;
2. un objet net de la scène a **la même largeur à l'écran** dans le nuage et
   dans la vidéo — il subsiste un décalage de position (parallaxe non corrigée),
   mais plus de différence de taille ;
3. les modes GÉOMÉTRIQUE et COULEUR restent grisés, et le bandeau rouge reste.

**À relever au passage** : la valeur de `fusion.blaze_drift_px` et la ligne
`Intrinsèques blaze : …` de `blaze_camera.py`. C'est la mesure directe de l'écart
entre la blaze-102 branchée et la 101 de l'étalonnage — l'entrée nécessaire
avant tout ré-étalonnage de ce montage.

## Hors périmètre, à garder en tête

Ce changement corrige la **taille**, pas le **recalage** : il restera un décalage
de position égal à la base stéréo des deux caméras plus la bascule. Le seul
correctif complet est d'étalonner ce montage avec l'assistant livré
précédemment — ce qui ferait aussi disparaître le `mismatch` et le
`blaze_intrinsics_mismatch`, et validerait au passage l'étape H sur la blaze-102.
