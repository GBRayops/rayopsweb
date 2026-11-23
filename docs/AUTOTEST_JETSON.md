# Auto-test de débit sur le Jetson — à faire AVANT la fenêtre matérielle

**Machine visée** : Jetson Orin NX Super, carrier board Yahboom, JetPack R36
(voir [`ORIN_NANO.md`](ORIN_NANO.md)).

**Ce document répond à une seule question** : ce Jetson peut-il enregistrer les
deux caméras en même temps sans perdre de frames ? Aucune caméra n'est
nécessaire pour y répondre, et c'est tout l'intérêt — la réponse doit arriver
**des semaines avant** que les caméras soient branchées, parce que si elle est
non, il faut changer le plan de tournage, pas improviser la montre en main.

Durée : ~15 minutes, dont 2 de mesure.

---

## 1. Ce qu'on cherche à accomplir (le contexte, en bref)

On veut enregistrer les capteurs BRUTS une fois — ToF blaze-101 et RGB
acA1300-75gc — pour ensuite les **rejouer indéfiniment à travers les mêmes
pipelines**. `depth_link.py`, `server.py` et tout le frontend tournent
inchangés : seul l'objet de capture terminal est échangé.

**Pourquoi ça vaut la peine.** Les caméras GigE Vision s'ouvrent en accès
**exclusif par périphérique**. Même branchées, elles ne servent **qu'une
personne à la fois**. Le rejeu supprime cette contention : plusieurs personnes
développent en parallèle, sur des postes **sans SDK Basler**. S'y ajoutent trois
choses qu'aucune donnée synthétique ne produit :

1. **suivi / ciblage** — du vrai mouvement, des occlusions, des cibles qui se
   croisent ;
2. **nuage de points** — le vrai bruit ToF et la vraie structure des pixels
   invalides (mur sans texture, spéculaire, contre-jour) ;
3. **fusion RGB↔profondeur** — sur des scènes réelles et non sur une mire.

**Ce que le rejeu ne remplacera jamais** : latence GVCP, perte de paquets,
rétroaction exposition/gain, dérive thermique. Le rejeu valide **le pipeline et
les pixels**, jamais **l'interaction avec le périphérique**.

Le format, le plan de tournage et la checklist du jour J sont dans
[`ENREGISTREMENT.md`](ENREGISTREMENT.md). Le présent document ne traite que du
pré-requis machine.

---

## 2. Pourquoi c'est LE risque n°1, et pourquoi c'est un test CPU

Les débits bruts à absorber, simultanément :

| Flux | Brut | Après FFV1 (~2,2× sur du réel) |
|---|---|---|
| RGB 1280×1024×3 @ 30 fps | **118 Mo/s** | ~54 Mo/s écrits |
| Profondeur 640×480×2 @ 20 fps | **12,3 Mo/s** | — jamais compressée |

La profondeur n'est **pas** compressée, et ce n'est pas négociable :
`Scan3dCoordinateScale = 0.15259` veut dire qu'un LSB vaut **0,15 mm**.

Le RGB, lui, passe par **FFV1 sans perte**. Et c'est là que le Jetson est mis à
l'épreuve : `ORIN_NANO.md` a déjà établi que **ni `h264_nvenc` ni
`h264_v4l2m2m` ne fonctionnent sur cette unité** (`nvenc` ne fonctionnera
jamais sur un Jetson — mauvaise bibliothèque de pilote), et le seul chemin
matériel réel, `nvv4l2h264enc` via GStreamer, encode du **H.264** — donc rien à
voir avec FFV1.

**Conclusion : l'encodage FFV1 est intégralement logiciel, sur les cœurs ARM.**
L'auto-test mesure donc autant le CPU que le disque, et c'est pour ça qu'un
chiffre mesuré sur un portable x86 ne dit rien d'utile ici.

Deux facteurs matériels décident, à vérifier avant de mesurer :

- **le stockage** : SSD M.2 NVMe ou carte SD ? Sur carte SD, 54 Mo/s soutenus
  est optimiste et le verdict sera probablement rouge. `ORIN_NANO.md`
  recommandait déjà le NVMe sur ce carrier board Yahboom ;
- **les horloges** : sans `nvpmodel -m 0` + `jetson_clocks`, on mesure une
  machine bridée et le verdict ne vaut rien.

---

## 3. Pré-vol (6 vérifications, ~10 min)

```bash
cd ~/rayopsweb
git pull                                  # récupérer record_session.py & co.
```

### 3.1 Horloges au maximum — sinon la mesure est fausse

```bash
sudo nvpmodel -m 0
sudo jetson_clocks
nvpmodel -q                               # doit afficher le mode 0
nproc                                     # nombre de cœurs disponibles à FFV1
```

> Noter le résultat de `nproc` : FFV1 est multithreadé par **tranches** (24 sur
> du 1280×1024), donc le nombre de cœurs est le premier déterminant du débit.

### 3.2 Le stockage est-il le NVMe ?

```bash
df -h ~/rayopsweb                         # noter le point de montage ET le %
lsblk -o NAME,SIZE,ROTA,MOUNTPOINT,MODEL  # chercher nvme0n1 vs mmcblk0
```

`mmcblk0` = carte SD → s'attendre à un verdict rouge et lire le §6 dès
maintenant. `nvme0n1` = SSD → bonnes chances.

### 3.3 Espace libre

Il faut **≥ 80 Go** pour une session complète (~30 Go) plus la marge de 2× que
l'enregistreur exige avant de démarrer, plus la seconde copie.

```bash
df -h ~/rayopsweb | awk 'NR==2 {print "libre :", $4}'
```

Si le `~` est sur un volume trop petit, enregistrer ailleurs :
`export RECORD_DIR=/mnt/nvme/recordings`.

### 3.4 ffmpeg : lequel, et sait-il faire du FFV1 ?

Point de vigilance réel : sur ce déploiement, ffmpeg n'est **pas** installé par
apt mais extrait du paquet Ubuntu (ffmpeg 4.4.2, voir `ORIN_NANO.md`). Le code
choisit `MEDIAMTX_FFMPEG_BIN` **s'il existe sur le disque**, sinon `ffmpeg` sur
le PATH (`sensor_recording.resolve_ffmpeg`). Il faut donc savoir lequel sera
utilisé, et vérifier CE binaire :

```bash
source .venv/bin/activate
FF=$(python3 -c "from record_replay import sensor_recording as sr; print(sr.resolve_ffmpeg())")
echo "binaire retenu : $FF"
"$FF" -hide_banner -version | head -1
"$FF" -hide_banner -encoders 2>/dev/null | grep -w ffv1 || echo "FFV1 ABSENT — bloquant"
"$FF" -hide_banner -h encoder=ffv1 2>/dev/null | grep -oE "\bbgr0\b|\bbgra\b" | sort -u \
  || echo "aucun format RGB 8 bits — voir la note ci-dessous"
```

Les deux dernières lignes doivent renvoyer quelque chose. **`bgr0`** est le
format demandé : du BGR 8 bits plus un octet de bourrage, donc un aller-retour
exact depuis `bgr24`.

> ⚠️ **Ne pas chercher `gbrp` ici.** L'encodeur ffv1 n'accepte le planaire GBR
> qu'à partir de 9 bits, et demander `-pix_fmt gbrp` ne lève **aucune erreur** :
> ffmpeg substitue en silence un format supporté. Ce piège a déjà été payé
> pendant le développement (voir [`ENREGISTREMENT.md`](ENREGISTREMENT.md) §2).
> C'est aussi pourquoi la question « ce ffmpeg 4.4.2 aarch64 encode-t-il
> vraiment sans perte ? » se tranche par le test du §7, et pas par lecture de
> la documentation : `test_pix_fmt_is_a_lossless_one` interroge le fichier
> produit avec `ffprobe`, et `test_bit_exact_rgb` compare les pixels.

### 3.5 Dépendances Python

L'enregistrement n'a besoin que de numpy (plus pypylon le jour J) :

```bash
python3 -c "import numpy, record_session; from record_replay import sensor_recording, replay_capture; print('imports OK')"
python3 -c "from pypylon import pylon; print('pypylon OK')"   # requis le jour J seulement
```

### 3.6 Rien d'autre ne doit tenir les caméras

Pas nécessaire pour l'auto-test (il ne touche aucune caméra), mais à savoir
avant le jour J :

```bash
pgrep -af "mediamtx_publisher|depth_publisher|record_session" || echo "aucun process concurrent"
```

---

## 4. Lancer l'auto-test

```bash
cd ~/rayopsweb && source .venv/bin/activate
RECORD_SELFTEST=1 python3 record_session.py
```

Aucune caméra n'est touchée. Le test écrit des frames synthétiques aux **vraies**
dimensions à travers les **vrais** écrivains, puis nettoie derrière lui.

Pour mesurer sur un autre volume que le défaut :

```bash
RECORD_SELFTEST=1 RECORD_DIR=/mnt/nvme/recordings python3 record_session.py
```

Sortie attendue, quatre lignes :

```
Auto-test de débit — AUCUNE caméra touchée
Auto-test depth : 1567.1 Mo/s atteints pour 12.3 Mo/s requis (marge 127.53×) — OK
Auto-test rgb : 995.2 Mo/s atteints pour 118.0 Mo/s requis (marge 8.44×) — OK
Auto-test rgb : plancher sur contenu incompressible 118.1 Mo/s (marge 1.00×)
```

---

## 5. Lire le résultat

### Pourquoi DEUX chiffres pour le RGB

Le coût de FFV1 dépend fortement du contenu, parce qu'il prédit chaque pixel
depuis ses voisins. Mesurer sur du bruit seul **condamnerait des machines
parfaitement capables** ; mesurer sur du dégradé seul donnerait un verdict
flatteur. D'où deux mesures :

| ligne | contenu | ce que ça veut dire |
|---|---|---|
| `Auto-test rgb : … — OK/INSUFFISANT` | frame structurée (dégradés + forme franche) | **ce à quoi s'attendre le jour J. C'est ce chiffre qui décide.** |
| `plancher sur contenu incompressible` | bruit aléatoire | le plancher absolu. Sous 1,00×, une scène très texturée (feuillage, gravier, mire fine) pourra faire perdre des frames |

La profondeur n'a **qu'un** chiffre : elle n'est pas compressée, donc son coût
ne dépend pas du contenu. Un second chiffre y serait trompeur.

### Grille de décision, sur la ligne « réaliste »

| marge | verdict | quoi faire |
|---|---|---|
| **≥ 1,5×** | vert | rien. Enregistrer selon le plan de tournage complet |
| **1,0× à 1,5×** | jaune | ça tient, mais sans coussin. Éviter les scènes très texturées pour les longs plans, et **surveiller la colonne « perte » sur la ligne de statistiques** pendant chaque plan |
| **< 1,0×** | rouge | appliquer les replis du §6 **maintenant**, puis re-mesurer |

Un plancher (bruit) sous 1,00× alors que le réaliste est vert n'est **pas** un
échec : c'est une note de vigilance. C'est d'ailleurs le cas du poste de
développement de référence.

### Référence pour comparer

Poste de développement Windows, NVMe, x86 (deux exécutions, pour donner l'idée
de la variance) :

| | réaliste | plancher | requis |
|---|---|---|---|
| profondeur | 1570–1640 Mo/s (128–134×) | — | 12,3 Mo/s |
| RGB | 890–995 Mo/s (7,6–8,4×) | 116–118 Mo/s (0,99–1,00×) | 118 Mo/s |

La variance d'une exécution à l'autre est de l'ordre de 10 % : ne pas
sur-interpréter un écart de quelques pourcents, et re-mesurer deux fois si le
verdict tombe près d'un seuil.

**Ne pas s'attendre à ces chiffres sur le Jetson** — 8 cœurs ARM contre un CPU
de bureau, c'est une autre classe de machine. Ce tableau ne sert qu'à situer
l'ordre de grandeur et à confirmer que l'outil de mesure fonctionne. La
profondeur devrait rester très largement au vert (12,3 Mo/s est peu pour
n'importe quel NVMe) ; c'est **la ligne RGB qui décide**.

---

## 6. Si c'est rouge : les replis, dans l'ordre

À appliquer du moins coûteux au plus coûteux, en re-mesurant après chacun.

### 6.1 Vérifier d'abord que ce n'est pas un faux rouge

- Horloges : `nvpmodel -q` affiche-t-il bien le mode 0 ? `jetson_clocks` a-t-il
  été relancé après le dernier redémarrage (il ne persiste pas) ?
- Stockage : la mesure a-t-elle porté sur le NVMe ou sur la carte SD ?
  Re-mesurer avec `RECORD_DIR` sur le NVMe.
- Charge : `tegrastats` dans un autre terminal pendant le test — un autre
  process (build npm, serveur qui tourne encore) fausserait tout.

### 6.2 Moins de frames plutôt que moins de qualité

```bash
RECORD_SELFTEST=1 RECORD_RGB_FPS=15 python3 record_session.py
```

Divise par deux la charge RGB. **Coût réel** : 15 fps suffisent pour la
profondeur, la fusion, le panneau caméra et la télémétrie ; c'est le **suivi de
cible sur mouvement rapide** qui y perd le plus. À arbitrer avec l'équipe, pas
tout seul.

### 6.3 Enregistrer la profondeur seule pour les plans où le RGB n'est pas le sujet

```bash
RECORD_SENSORS=depth python3 record_session.py
```

La profondeur seule a ~128× de marge : elle passera partout. Les plans 2, 7, 9
et 10 du plan de tournage ([`ENREGISTREMENT.md`](ENREGISTREMENT.md) §6) sont
déjà des plans profondeur ou quasi.

### 6.4 Plans plus courts

`RECORD_SECONDS=10`. Ne change pas le débit instantané, mais réduit la durée
pendant laquelle il doit être soutenu — utile si la perte apparaît
progressivement (thermique, cache disque qui se remplit) plutôt que d'emblée.

### 6.5 Dernier recours : `RECORD_CRC=0`

```bash
RECORD_SELFTEST=1 RECORD_CRC=0 python3 record_session.py
```

Récupère ~6 % d'un cœur. **Ce qu'on perd est important** : le `crc32` par frame
est ce qui transforme « FFV1 est sans perte » d'une affirmation en un fait
vérifiable sur place, avant que le matériel ne reparte. Sans lui, le sans-perte
devient *supposé*. `verify_recording.py` le signalera dans chaque rapport. À ne
faire que si tout le reste a échoué.

> Le repli `RECORD_RGB_CODEC=raw` existe mais **empire le problème de disque**
> (118 Mo/s écrits au lieu de 54) tout en supprimant la charge CPU d'encodage.
> Il n'a de sens que si la mesure montre un plafond **CPU** avec un disque très
> rapide. À trancher au vu du contraste entre les lignes « réaliste » et
> « plancher » : un écart faible entre les deux désigne le disque, un écart
> important désigne le CPU.

---

## 7. Tant qu'on y est : la répétition sans matériel (~5 min)

L'auto-test mesure le débit. Ces deux commandes vérifient que le **déploiement**
est bon, toujours sans aucune caméra — et donc que le jour J ne servira qu'à
enregistrer, pas à déboguer.

```bash
cd ~/rayopsweb && source .venv/bin/activate
python3 -m unittest tests.test_sensor_recording          # 46 tests, ~8 s
```

Le test central enregistre des sources synthétiques, les rejoue par les vraies
classes de rejeu et exige l'**égalité bit-à-bit** : il couvre d'un coup
l'écrivain, l'index, FFV1, le décodeur et l'ordonnanceur. S'il passe ici, FFV1
est prouvé sans perte **sur ce ffmpeg-là et cette architecture-là** — ce qui est
la vraie question sur aarch64 avec ffmpeg 4.4.2.

Puis un enregistrement réel de 5 secondes suivi de sa vérification :

```bash
RECORD_SECONDS=5 RECORD_NOTE="essai jetson" python3 record_session.py 2>&1 | tail -5
```

Sans caméra branchée, ça échouera à l'ouverture — c'est attendu. Pour un essai
complet du chemin d'écriture, faire tourner l'auto-test qui, lui, écrit
vraiment.

---

## 8. Ce qu'il faut rapporter

Coller ce bloc et son résultat :

```bash
cd ~/rayopsweb && source .venv/bin/activate
{
  echo "=== machine ==="
  uname -m; nproc; nvpmodel -q | tr '\n' ' '; echo
  cat /etc/nv_tegra_release 2>/dev/null | head -1
  echo "=== stockage ==="
  lsblk -o NAME,SIZE,ROTA,MOUNTPOINT | grep -E "nvme|mmcblk"
  df -h ~/rayopsweb | tail -1
  echo "=== ffmpeg ==="
  python3 -c "from record_replay import sensor_recording as sr; print(sr.resolve_ffmpeg())"
  $(python3 -c "from record_replay import sensor_recording as sr; print(sr.resolve_ffmpeg())") -hide_banner -version | head -1
  echo "=== tests ==="
  python3 -m unittest tests.test_sensor_recording 2>&1 | tail -3
  echo "=== auto-test ==="
  RECORD_SELFTEST=1 python3 record_session.py 2>&1 | grep "Auto-test"
} 2>&1 | tee ~/autotest_jetson.txt
```

Les quatre chiffres qui comptent : **marge RGB réaliste**, **marge RGB
plancher**, **marge profondeur**, et **NVMe ou carte SD**.

---

## 9. Ensuite

- Vert ou jaune → le plan de tournage complet de
  [`ENREGISTREMENT.md`](ENREGISTREMENT.md) §6 tient. Prévoir le disque externe
  pour la seconde copie **avant** le jour J.
- Rouge après les replis → il faut réduire le plan de tournage, et c'est une
  décision d'équipe : ce qui saute en premier est le long plan de fond (#13,
  3 min, ~12 Go), puis la cadence RGB des plans de suivi.

Le jour de la capture, la règle est simple : **on n'écrit pas de code**. Si un
changement s'avère nécessaire ce jour-là, c'est que cette étape-ci a été
sautée — et la bonne réaction est d'enregistrer **plus de plans** avec l'outil
tel quel plutôt que d'éditer du code la montre en main.
