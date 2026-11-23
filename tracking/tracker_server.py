"""Moteurs de suivi de cible CÔTÉ SERVEUR — port OpenCV/numpy des moteurs
frontend (`frontend/src/lib/trackers/{lineTracker,flowTracker}.ts`).

Module de VISION PURE : pas de thread, pas de socket, pas d'E/S. Le transport
(cadencement, hand-off de frames, client WebSocket) vit dans `tracking_link.py`,
le câblage dans `mediamtx_publisher.py`. On garde volontairement la MÊME
interface que côté TypeScript — `init(gray, w, h, roi) -> bool` et
`update(gray, w, h) -> TrackerResult`, géométrie VIDÉO-normalisée 0..1 — pour
que les deux implémentations restent du code miroir, comparables ligne à ligne
(et diffables quand on règle une constante d'un côté).

`gray` est une image de luminance `uint8 (h, w)` contiguë, déjà sous-échantillonnée
à `PROC_W` par l'appelant (même largeur de traitement que `useTracker.ts`, donc
coût CPU et comportement comparables).

Le résultat est déjà exactement la forme acceptée par `server.py::ws_gimbal`
(`{status, point, line, box, angle, score}`) — voir `to_wire()`.

DIVERGENCES ASSUMÉES par rapport au TS (chacune commentée à son emplacement) :
  1. Le scan perpendiculaire du moteur Fil trouve réellement des inliers. Le TS
     indexait un `Uint8Array` avec des coordonnées fractionnaires (→ `undefined`
     → `NaN`), donc la branche inlier était morte et le statut toujours
     « perdu ». Corrigé des deux côtés dans le même lot (voir `gx`/`gy` du TS).
  2. LK PYRAMIDAL (`LK_LEVELS=2`) au lieu du LK mono-échelle maison. Nécessaire :
     à 15-20 Hz le déplacement inter-frame double par rapport aux ~30 Hz du
     navigateur, et une fenêtre 17×17 mono-échelle plafonne vers 2-4 px/frame.
     Mettre `LK_LEVELS=0` pour comparer à comportement égal avec le frontend.
  3. Rejet LK par `minEigThreshold` (λmin) plutôt que `det < 1e-4`. Strictement
     mieux : `det` reste grand dès qu'UNE valeur propre est grande (problème
     d'ouverture), donc le TS accepte des points d'arête qui glissent le long
     de l'arête.
  4. Coins évalués à tous les pixels (OpenCV) et non sur une grille de 4 px.
     `CORNER_STEP` ne survit que comme espacement minimal, ce qu'il était
     réellement. Positions sous-pixel, plus de candidats avant le NMS.
  5. `angle` reste dans [0, 180) même pour un `theta` négatif : le `%` de JS est
     un reste (signé), celui de Python un modulo. Python est conforme au contrat
     documenté du champ.
  6. `init()` en échec est limité en débit par l'appelant après
     `INIT_MAX_TRIES` (voir `tracking_link.py`) — le TS ré-essaie à la cadence
     vidéo indéfiniment, ce qui est une fuite CPU invisible sur un process
     headless.
"""
import argparse
import logging
import math

import cv2
import numpy as np

logger = logging.getLogger("tracker_server")

# Largeur de traitement — identique à PROC_W de useTracker.ts.
PROC_W = 480

# --- Constantes du moteur Fil (verbatim de lineTracker.ts) -----------------
SAMPLES = 40        # points échantillonnés le long du segment suivi
PERP_BASE = 22      # px : demi-largeur de scan perpendiculaire
PERP_GROW = 12      # px : élargissement par frame quand perdu
PERP_MAX = 150      # px
EDGE_MIN = 14       # gradient mini pour retenir une arête
MIN_INLIERS = 6     # points d'arête mini pour re-caler
MIN_SEG_LEN = 25    # px : garde-fou, longueur mini du segment suivi
SPREAD_REF = 40     # px : étalement des inliers sous lequel la confiance baisse
SCORE_LOST_LINE = 0.3
EMA_A = 0.4         # lissage de l'angle (pondéré par la confiance)
EMA_END = 0.4       # lissage des bornes du segment

# --- Constantes du moteur Objet (verbatim de flowTracker.ts) ---------------
MAX_POINTS = 40
MIN_POINTS = 6      # sous ce nombre de points bons → perdu
RESEED_BELOW = 20   # re-sème des coins sous ce nombre
WIN = 8             # demi-fenêtre LK (px) → fenêtre 17×17
LK_ITERS = 6
FB_MAX = 2.0        # erreur forward-backward max (px)
CORNER_STEP = 4     # ne sert plus qu'à l'espacement minimal (divergence 4)
SCORE_LOST_FLOW = 0.35

# Niveaux de pyramide LK — voir divergence 2. 0 = mono-échelle comme le TS.
LK_LEVELS = 2
_LK_PARAMS = dict(
    winSize=(2 * WIN + 1, 2 * WIN + 1),
    maxLevel=LK_LEVELS,
    criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, LK_ITERS, 0.1),
    minEigThreshold=1e-4,  # voir divergence 3
)

CORNER_BLOCK = 7            # == le voisinage 7×7 (r=3) du TS
CORNER_MIN_DIST = CORNER_STEP * 1.5   # 6 px, == minDist2 du TS
CORNER_QUALITY = 1e-4       # seuil RELATIF quasi désactivé : c'est le seuil
                            # ABSOLU ci-dessous qui décide, comme dans le TS.
CORNER_HALO = 3             # marge de recadrage = rayon du bloc de structure

# Seuil ABSOLU équivalent au `lambdaMin > 40` de flowTracker.ts. Le TS seuille
# une somme 7×7 de produits de différences centrales demi-échelle ; OpenCV
# pré-normalise ses dérivées Sobel-3 par 1/((1<<(ksize-1)) * blockSize * 255),
# d'où un facteur d'échelle théorique de (8/(4*7*255))**2 = 1.255e-6 — mesuré
# 1.03e-6 (±7 % selon la texture) sur ce Jetson. 40 * ~1.0e-6 ≈ 4e-5.
# C'est la SEULE constante de ce fichier qui soit une CALIBRATION et non une
# transcription : à re-régler sur des images réelles si le semis de coins est
# trop permissif (init qui accroche du bruit) ou trop strict (init qui échoue
# sur une cible pourtant texturée).
CORNER_LAMBDA_MIN_CV = 4.0e-5


class TrackerResult:
    """Résultat de suivi, géométrie VIDÉO-normalisée 0..1 — même forme que
    `TrackerResult` de `frontend/src/lib/trackers/types.ts`."""

    __slots__ = ("status", "point", "line", "box", "angle", "score")

    def __init__(self, status, point=None, line=None, box=None, angle=0.0, score=0.0):
        self.status = status      # 'idle' | 'locked' | 'lost'
        self.point = point        # {'x','y'} | None
        self.line = line          # [x1,y1,x2,y2] | None
        self.box = box            # {'x','y','w','h'} | None
        self.angle = angle        # degrés, [0,180)
        self.score = score        # 0..1

    def to_wire(self):
        """Dict prêt pour `{cmd:"track", ...}`. Assainit les flottants non
        finis : `json.dumps(nan)` produit un `NaN` nu, JSON invalide, que le
        `JSON.parse` du navigateur (useGimbalLink.ts) rejette — le handler sort
        et TOUS les onglets se figent silencieusement sur un gimbal périmé."""
        return {
            "status": self.status,
            "point": _finite_pt(self.point),
            "line": _finite_list(self.line),
            "box": _finite_box(self.box),
            "angle": _finite(self.angle, 0.0),
            "score": _finite(self.score, 0.0),
        }


def _finite(v, fallback=None):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return fallback
    return f if math.isfinite(f) else fallback


def _finite_pt(p):
    if not p:
        return None
    x, y = _finite(p.get("x")), _finite(p.get("y"))
    return None if x is None or y is None else {"x": x, "y": y}


def _finite_list(values):
    if not values:
        return None
    out = [_finite(v) for v in values]
    return None if any(v is None for v in out) else out


def _finite_box(b):
    if not b:
        return None
    out = {k: _finite(b.get(k)) for k in ("x", "y", "w", "h")}
    return None if any(v is None for v in out.values()) else out


# --- Miroir de cvutil.ts ---------------------------------------------------

def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def median(values):
    """Médiane — [] → 0, longueur paire → moyenne des deux valeurs centrales
    (mêmes conventions que `median()` de cvutil.ts, donc `np.median`)."""
    if len(values) == 0:
        return 0.0
    return float(np.median(np.asarray(values, dtype=np.float64)))


def principal_axis(pts):
    """Direction principale (PCA) d'un nuage 2D → (theta rad, cx, cy).

    Transcription LITTÉRALE de `principalAxis` (cvutil.ts) — vecteur propre de
    la plus grande valeur propre, forme fermée 2×2, repli dégénéré compris.
    Volontairement PAS `cv2.PCACompute` : le signe et la sélection du vecteur
    propre n'y sont pas garantis identiques, et tout l'intérêt est qu'un
    relecteur puisse diffé les deux fichiers.
    """
    pts = np.asarray(pts, dtype=np.float64)
    m = pts.mean(axis=0)
    d = pts - m
    sxx = float((d[:, 0] * d[:, 0]).sum())
    sxy = float((d[:, 0] * d[:, 1]).sum())
    syy = float((d[:, 1] * d[:, 1]).sum())
    t = (sxx + syy) / 2.0
    dd = math.sqrt(((sxx - syy) / 2.0) ** 2 + sxy * sxy)
    l1 = t + dd  # plus grande valeur propre
    vx = sxy
    vy = l1 - sxx
    if abs(vx) + abs(vy) < 1e-6:
        vx, vy = 1.0, 0.0
    return math.atan2(vy, vx), float(m[0]), float(m[1])


_TAU = math.pi


def ema_angle(prev, nxt, alpha):
    """Lissage EMA d'un angle de DROITE (période π), repli géré."""
    d = ((nxt - prev + _TAU / 2) % _TAU + _TAU) % _TAU - _TAU / 2
    return prev + alpha * d


# --- Moteur Fil ------------------------------------------------------------

class LineTrackerCV:
    """Suit un segment de droite fini (câble, fil, arête franche) par scan
    d'arêtes perpendiculaire — port de `LineTracker` (lineTracker.ts)."""

    def __init__(self):
        self.theta = 0.0
        self.ax = self.ay = self.bx = self.by = 0.0
        self.perp = PERP_BASE
        self.ready = False
        self._gx = None
        self._gy = None
        # Pourquoi le dernier `init()` a échoué : ('texture', trouvés, requis).
        # `init()` garde sa signature `-> bool` (interface miroir du TS) ; c'est
        # l'appelant qui lit cet attribut pour expliquer l'échec à l'opérateur
        # au lieu d'afficher un « cible perdue » trompeur.
        self.init_reason = None
        self._last_found = 0

    def _grad(self, gray):
        # `ksize=1` donne exactement le noyau [-1, 0, 1] SANS mise à l'échelle,
        # donc bit-pour-bit les `gx`/`gy` du TS (différence centrale brute) —
        # vérifié. `EDGE_MIN = 14` se transpose donc tel quel, sur la plage
        # brute ±510. Le mode de bordure est sans effet : tous les appelants
        # excluent déjà les lignes/colonnes 0 et w-1/h-1.
        self._gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=1)
        self._gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=1)

    def init(self, gray, w, h, roi):
        self._grad(gray)
        x0 = max(1, math.floor(roi["x"] * w))
        y0 = max(1, math.floor(roi["y"] * h))
        x1 = min(w - 2, math.ceil((roi["x"] + roi["w"]) * w))
        y1 = min(h - 2, math.ceil((roi["y"] + roi["h"]) * h))
        acc = self._acquire(w, h, x0, y0, x1, y1)
        if acc is None:
            # Pas assez de points d'arête francs dans la ROI.
            self.init_reason = ("texture", self._last_found, MIN_INLIERS)
            return False
        self.init_reason = None
        self.theta, self.ax, self.ay, self.bx, self.by = acc
        self.perp = PERP_BASE
        self.ready = True
        return True

    def _acquire(self, w, h, x0, y0, x1, y1):
        """Scanne une région, retient les points à fort gradient, ajuste la
        droite par PCA et borne le segment aux projections extrêmes de CES
        points. Partagée par l'amorçage (ROI) et la ré-acquisition après perte.
        """
        step = max(1, int(math.floor(min(x1 - x0, y1 - y0) / 40)))
        # Les bornes peuvent être fractionnaires (ré-acquisition : clamp de
        # ax/bx flottants), comme dans le TS — on garde les coordonnées
        # fractionnaires dans `pts` et on n'arrondit QUE l'échantillonnage du
        # gradient, exactement ce que font gx/gy côté TS.
        ys = np.arange(y0, y1 + 1e-9, step, dtype=np.float64)
        xs = np.arange(x0, x1 + 1e-9, step, dtype=np.float64)
        if ys.size == 0 or xs.size == 0:
            return None
        yi = np.clip(np.rint(ys), 1, h - 2).astype(np.intp)
        xi = np.clip(np.rint(xs), 1, w - 2).astype(np.intp)
        sgx = self._gx[np.ix_(yi, xi)]
        sgy = self._gy[np.ix_(yi, xi)]
        keep = (sgx * sgx + sgy * sgy) >= float(EDGE_MIN * EDGE_MIN)
        self._last_found = int(keep.sum())
        if self._last_found < MIN_INLIERS:
            return None
        # `np.nonzero` parcourt en ordre ligne-major (y externe, x interne),
        # identique au `for y { for x }` du TS — donc pts[0] et les égalités de
        # projection se départagent pareil.
        ky, kx = np.nonzero(keep)
        pts = np.column_stack((xs[kx], ys[ky]))

        theta, cx, cy = principal_axis(pts)
        ux, uy = math.cos(theta), math.sin(theta)
        t = (pts[:, 0] - cx) * ux + (pts[:, 1] - cy) * uy
        imin = int(t.argmin())   # argmin/argmax rendent la PREMIÈRE occurrence,
        imax = int(t.argmax())   #   comme les comparaisons strictes du TS
        t_min, t_max = float(t[imin]), float(t[imax])
        if t_max - t_min < MIN_SEG_LEN:
            # Nuage trop compact : ré-étend symétriquement autour du centre
            # (garde-fou de longueur, pas une vraie détection).
            mid = (t_min + t_max) / 2.0
            hx = cx + mid * ux
            hy = cy + mid * uy
            return (theta,
                    hx - (MIN_SEG_LEN / 2) * ux, hy - (MIN_SEG_LEN / 2) * uy,
                    hx + (MIN_SEG_LEN / 2) * ux, hy + (MIN_SEG_LEN / 2) * uy)
        return (theta,
                float(pts[imin, 0]), float(pts[imin, 1]),
                float(pts[imax, 0]), float(pts[imax, 1]))

    def update(self, gray, w, h):
        if not self.ready:
            return self._result("idle", 0.0, w, h)
        self._grad(gray)

        ux, uy = math.cos(self.theta), math.sin(self.theta)
        nx, ny = -uy, ux           # normale
        mx = (self.ax + self.bx) / 2.0
        my = (self.ay + self.by) / 2.0
        length = max(MIN_SEG_LEN, math.hypot(self.bx - self.ax, self.by - self.ay))
        # Débordement : suit la croissance/dérive du fil sans revenir à balayer
        # toute la frame.
        overhang = clamp(length * 0.25, 15, 80)
        half = length / 2.0 + overhang
        sstep = (2.0 * half) / SAMPLES

        s = -half + np.arange(SAMPLES, dtype=np.float64) * sstep
        bxi = mx + s * ux
        byi = my + s * uy
        inframe = (bxi >= 0) & (bxi <= w - 1) & (byi >= 0) & (byi <= h - 1)
        attempted = int(inframe.sum())

        # Scan perpendiculaire vectorisé : pour chaque échantillon, l'offset qui
        # maximise |g · n|. `np.rint` est LE correctif de la divergence 1.
        o = np.arange(-self.perp, self.perp + 1, dtype=np.float64)
        X = bxi[:, None] + o[None, :] * nx
        Y = byi[:, None] + o[None, :] * ny
        ok = inframe[:, None] & (X >= 1) & (X <= w - 2) & (Y >= 1) & (Y <= h - 2)
        xi = np.clip(np.rint(X), 1, w - 2).astype(np.intp)
        yi = np.clip(np.rint(Y), 1, h - 2).astype(np.intp)
        g = np.abs(self._gx[yi, xi] * nx + self._gy[yi, xi] * ny)
        g = np.where(ok, g, -np.inf)
        best_idx = g.argmax(axis=1)          # première occurrence du maximum
        best_val = g[np.arange(SAMPLES), best_idx]
        found = best_val > EDGE_MIN          # strict, comme `grad > best`

        n_in = int(found.sum())
        if n_in:
            off = o[best_idx[found]]
            inliers = np.column_stack((bxi[found] + off * nx, byi[found] + off * ny))
        else:
            inliers = np.empty((0, 2), dtype=np.float64)

        score = (n_in / attempted) if attempted > 0 else 0.0

        if n_in >= MIN_INLIERS:
            theta, cx, cy = principal_axis(inliers)
            fux, fuy = math.cos(theta), math.sin(theta)
            t = (inliers[:, 0] - cx) * fux + (inliers[:, 1] - cy) * fuy
            imin, imax = int(t.argmin()), int(t.argmax())
            # Un nuage d'inliers compact ne dit presque rien sur l'orientation
            # réelle du fil — on réduit d'autant la confiance sur l'angle.
            confidence = clamp((float(t[imax]) - float(t[imin])) / SPREAD_REF, 0.2, 1)
            self.theta = ema_angle(self.theta, theta, EMA_A * confidence)
            self.ax += EMA_END * (float(inliers[imin, 0]) - self.ax)
            self.ay += EMA_END * (float(inliers[imin, 1]) - self.ay)
            self.bx += EMA_END * (float(inliers[imax, 0]) - self.bx)
            self.by += EMA_END * (float(inliers[imax, 1]) - self.by)
            if math.hypot(self.bx - self.ax, self.by - self.ay) < MIN_SEG_LEN:
                cx2 = (self.ax + self.bx) / 2.0
                cy2 = (self.ay + self.by) / 2.0
                u2x, u2y = math.cos(self.theta), math.sin(self.theta)
                self.ax = cx2 - (MIN_SEG_LEN / 2) * u2x
                self.ay = cy2 - (MIN_SEG_LEN / 2) * u2y
                self.bx = cx2 + (MIN_SEG_LEN / 2) * u2x
                self.by = cy2 + (MIN_SEG_LEN / 2) * u2y
            self.perp = PERP_BASE
            status = "locked" if score >= SCORE_LOST_LINE else "lost"
        else:
            self.perp = min(PERP_MAX, self.perp + PERP_GROW)
            # Ré-acquisition immédiate sur une zone élargie du `perp` courant
            # autour du dernier segment connu.
            x0 = clamp(min(self.ax, self.bx) - self.perp, 1, w - 2)
            y0 = clamp(min(self.ay, self.by) - self.perp, 1, h - 2)
            x1 = clamp(max(self.ax, self.bx) + self.perp, 1, w - 2)
            y1 = clamp(max(self.ay, self.by) + self.perp, 1, h - 2)
            acc = self._acquire(w, h, x0, y0, x1, y1)
            if acc is not None:
                self.theta, self.ax, self.ay, self.bx, self.by = acc
                self.perp = PERP_BASE
            status = "lost"

        return self._result(status, score, w, h)

    def _result(self, status, score, w, h):
        """Point du fil le plus proche du centre écran (clampé à l'étendue
        réellement suivie) + le segment lui-même, en vidéo-normalisé."""
        if status == "idle":
            return TrackerResult("idle")
        ux, uy = math.cos(self.theta), math.sin(self.theta)
        length = math.hypot(self.bx - self.ax, self.by - self.ay)
        t = (w / 2.0 - self.ax) * ux + (h / 2.0 - self.ay) * uy
        t = clamp(t, 0, length)  # ne jamais viser au-delà du fil visible
        tx = self.ax + t * ux
        ty = self.ay + t * uy
        return TrackerResult(
            status,
            point={"x": clamp(tx / w, 0, 1), "y": clamp(ty / h, 0, 1)},
            line=[clamp(self.ax / w, 0, 1), clamp(self.ay / h, 0, 1),
                  clamp(self.bx / w, 0, 1), clamp(self.by / h, 0, 1)],
            # Divergence 5 : le `%` de Python est un modulo, donc [0,180) même
            # pour un theta négatif (le reste signé de JS pouvait rendre -49).
            angle=(math.degrees(self.theta) + 180.0) % 180.0,
            score=score,
        )


# --- Moteur Objet ----------------------------------------------------------

class FlowTrackerCV:
    """Suit un objet quelconque par flux optique Lucas-Kanade + robustesse
    Median-Flow — port de `FlowTracker` (flowTracker.ts)."""

    def __init__(self):
        self.prev = None
        self.pts = np.empty((0, 1, 2), dtype=np.float32)
        self.box = [0.0, 0.0, 0.0, 0.0]   # x, y, w, h en px
        self.seeded = 1
        self.ready = False
        # Voir LineTrackerCV.init_reason — même contrat.
        self.init_reason = None

    def init(self, gray, w, h, roi):
        self.box = [
            clamp(roi["x"] * w, 0, w),
            clamp(roi["y"] * h, 0, h),
            clamp(roi["w"] * w, 1, w),
            clamp(roi["h"] * h, 1, h),
        ]
        pts = self._detect_corners(gray, w, h, self.box)
        if len(pts) < MIN_POINTS:
            # Pas assez de coins exploitables : ROI trop petite pour en contenir
            # MIN_POINTS espacés de CORNER_MIN_DIST, ou surface sans texture.
            self.init_reason = ("texture", len(pts), MIN_POINTS)
            return False
        self.init_reason = None
        self.pts = pts
        self.seeded = len(pts)
        self.prev = gray.copy()  # le buffer courant peut être réutilisé
        self.ready = True
        return True

    def update(self, gray, w, h):
        if not self.ready or self.prev is None or len(self.pts) == 0:
            return self._result("idle", 0.0, w, h)

        # 1) LK avant + contrôle forward-backward.
        p0 = self.pts
        p1, st1, _ = cv2.calcOpticalFlowPyrLK(self.prev, gray, p0, None, **_LK_PARAMS)
        p0r, st2, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev, p1, None, **_LK_PARAMS)
        a = p0.reshape(-1, 2)
        b = p1.reshape(-1, 2)
        c = p0r.reshape(-1, 2)
        fb = np.hypot(c[:, 0] - a[:, 0], c[:, 1] - a[:, 1])
        keep = (
            (st1.ravel() == 1) & (st2.ravel() == 1) & (fb <= FB_MAX)
            & (b[:, 0] >= 0) & (b[:, 0] < w) & (b[:, 1] >= 0) & (b[:, 1] < h)
        )
        frm = a[keep]
        to = b[keep]
        n_kept = len(to)

        score = n_kept / max(1, self.seeded)

        if n_kept >= MIN_POINTS:
            # 2) Translation médiane (robuste), échelle médiane par paires.
            mdx = median(to[:, 0] - frm[:, 0])
            mdy = median(to[:, 1] - frm[:, 1])
            scale_r = self._median_scale(frm, to)

            cx = self.box[0] + self.box[2] / 2.0 + mdx
            cy = self.box[1] + self.box[3] / 2.0 + mdy
            nw = clamp(self.box[2] * scale_r, 8, w)
            nh = clamp(self.box[3] * scale_r, 8, h)
            self.box = [cx - nw / 2.0, cy - nh / 2.0, nw, nh]
            self.pts = to.reshape(-1, 1, 2).astype(np.float32)

            # 3) Re-semis dans la boîte courante quand les points se raréfient.
            if len(self.pts) < RESEED_BELOW:
                fresh = self._detect_corners(gray, w, h, self.box)
                self._merge_points(fresh)
                self.seeded = max(self.seeded, len(self.pts))
            status = "locked" if score >= SCORE_LOST_FLOW else "lost"
        else:
            # Perdu : garde la dernière boîte, tente une ré-acquisition dans une
            # zone élargie autour d'elle (l'objet peut revenir).
            grow = 1.6
            gx = self.box[0] + self.box[2] / 2.0
            gy = self.box[1] + self.box[3] / 2.0
            gw = clamp(self.box[2] * grow, 8, w)
            gh = clamp(self.box[3] * grow, 8, h)
            fresh = self._detect_corners(gray, w, h, [gx - gw / 2.0, gy - gh / 2.0, gw, gh])
            if len(fresh) >= MIN_POINTS:
                self.pts = fresh
                self.seeded = len(fresh)
            status = "lost"

        self.prev = gray.copy()
        return self._result(status, score, w, h)

    @staticmethod
    def _median_scale(frm, to):
        """Échelle médiane : rapport des distances entre paires de points
        (avant/après). Le double parcours strié est transcrit LITTÉRALEMENT du
        TS — noter que `j` part de `i+1` avec le même pas, donc le sous-ensemble
        parcouru en `j` n'est PAS celui de `i` : c'est ce que fait le code."""
        n = len(frm)
        stride = (n // 12) if n > 12 else 1
        ratios = []
        for i in range(0, n, stride):
            for j in range(i + 1, n, stride):
                d0 = math.hypot(frm[i][0] - frm[j][0], frm[i][1] - frm[j][1])
                d1 = math.hypot(to[i][0] - to[j][0], to[i][1] - to[j][1])
                if d0 > 1:
                    ratios.append(d1 / d0)
        s = median(ratios) if ratios else 1.0
        return clamp(s, 0.9, 1.1)  # borne le changement d'échelle par frame

    @staticmethod
    def _detect_corners(gray, w, h, box):
        """Coins Shi-Tomasi dans une boîte, avec le seuil ABSOLU du TS.

        `qualityLevel` d'OpenCV est RELATIF (fraction du meilleur coin) alors que
        le TS seuille en ABSOLU (`lambdaMin > 40`). Substituer l'un à l'autre
        changerait le comportement dans le mauvais sens : sur une ROI sans
        texture, un seuil relatif rend quand même 40 « coins » et `init()`
        réussirait sur du bruit. On détecte donc très permissivement, puis on
        applique le seuil absolu — `goodFeaturesToTrack` rend déjà ses résultats
        triés par force décroissante et après NMS, et un point suppresseur est
        toujours plus fort que sa victime, donc filtrer APRÈS le NMS puis tronquer
        à MAX_POINTS reproduit l'ordre seuil → NMS → top 40 du TS.
        """
        x0 = int(clamp(math.floor(box[0]), 1, w - 2))
        y0 = int(clamp(math.floor(box[1]), 1, h - 2))
        x1 = int(clamp(math.ceil(box[0] + box[2]), 1, w - 2))
        y1 = int(clamp(math.ceil(box[1] + box[3]), 1, h - 2))
        empty = np.empty((0, 1, 2), dtype=np.float32)
        if x1 <= x0 or y1 <= y0:
            return empty

        # Halo = rayon du bloc de structure : évite que la bordure du recadrage
        # (réflexion OpenCV) ne fabrique des coins que le TS ne verrait pas.
        hx0 = max(0, x0 - CORNER_HALO)
        hy0 = max(0, y0 - CORNER_HALO)
        hx1 = min(w - 1, x1 + CORNER_HALO)
        hy1 = min(h - 1, y1 + CORNER_HALO)
        crop = gray[hy0:hy1 + 1, hx0:hx1 + 1]
        if crop.shape[0] < CORNER_BLOCK or crop.shape[1] < CORNER_BLOCK:
            return empty

        # `gradientSize` n'est pas acceptable en mot-clé sur cette surcharge du
        # binding Python — on l'omet : sa valeur par défaut est déjà 3, celle
        # qu'attend le `cornerMinEigenVal(crop, CORNER_BLOCK, 3)` ci-dessous.
        found = cv2.goodFeaturesToTrack(
            crop, maxCorners=0, qualityLevel=CORNER_QUALITY,
            minDistance=CORNER_MIN_DIST, blockSize=CORNER_BLOCK,
            useHarrisDetector=False,
        )
        if found is None or len(found) == 0:
            return empty

        lam = cv2.cornerMinEigenVal(crop, CORNER_BLOCK, 3)
        cc = found.reshape(-1, 2)
        ix = np.clip(np.rint(cc[:, 0]), 0, crop.shape[1] - 1).astype(np.intp)
        iy = np.clip(np.rint(cc[:, 1]), 0, crop.shape[0] - 1).astype(np.intp)
        strong = lam[iy, ix] >= CORNER_LAMBDA_MIN_CV
        cc = cc[strong]
        if len(cc) == 0:
            return empty

        gxs = cc[:, 0] + hx0
        gys = cc[:, 1] + hy0
        inbox = (gxs >= x0) & (gxs <= x1) & (gys >= y0) & (gys <= y1)
        chosen = np.column_stack((gxs[inbox], gys[inbox]))[:MAX_POINTS]
        return chosen.reshape(-1, 1, 2).astype(np.float32)

    def _merge_points(self, fresh):
        """Ajoute des points frais sans doublonner ceux déjà suivis."""
        if len(fresh) == 0:
            return
        min_d2 = (CORNER_STEP * 1.5) ** 2
        cur = list(self.pts.reshape(-1, 2))
        for f in fresh.reshape(-1, 2):
            if len(cur) >= MAX_POINTS:
                break
            if all((p[0] - f[0]) ** 2 + (p[1] - f[1]) ** 2 >= min_d2 for p in cur):
                cur.append(f)
        self.pts = np.asarray(cur, dtype=np.float32).reshape(-1, 1, 2)

    def _result(self, status, score, w, h):
        if status == "idle":
            return TrackerResult("idle")
        cx = self.box[0] + self.box[2] / 2.0
        cy = self.box[1] + self.box[3] / 2.0
        return TrackerResult(
            status,
            point={"x": clamp(cx / w, 0, 1), "y": clamp(cy / h, 0, 1)},
            # Non clampée, comme côté TS (le frontend sait afficher une boîte
            # qui déborde du cadre).
            box={"x": self.box[0] / w, "y": self.box[1] / h,
                 "w": self.box[2] / w, "h": self.box[3] / h},
            angle=0.0,
            score=score,
        )


def make_tracker(mode):
    """'line' → moteur Fil, 'object' → moteur Objet (mêmes noms que TrackMode
    côté frontend)."""
    return FlowTrackerCV() if mode == "object" else LineTrackerCV()


def to_gray(frame_bgr, proc_w=PROC_W):
    """Frame BGR pleine résolution → luminance sous-échantillonnée (proc_w).

    Même ordre que le navigateur (`drawImage` réduit en couleur, puis passe
    luma) : `INTER_AREA` approche le filtre de réduction du navigateur, et le
    0.299/0.587/0.114 de `COLOR_BGR2GRAY` colle à 1 LSB près au
    `(77R+150G+29B)>>8` du TS. Pas de sur-échantillonnage si la source est plus
    étroite que proc_w (le TS agrandissait, sans intérêt).
    """
    h, w = frame_bgr.shape[:2]
    pw = min(proc_w, w)
    ph = max(1, round(pw * h / w))
    small = cv2.resize(frame_bgr, (pw, ph), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), pw, ph


# --- Banc d'essai autonome -------------------------------------------------

def _main():
    """Fait tourner un moteur sur un fichier vidéo ou une caméra, sans serveur
    ni caméra Basler — sert à régler les constantes et à comparer numériquement
    avec le moteur TS sur la même séquence d'images."""
    ap = argparse.ArgumentParser(description="Banc d'essai des moteurs de suivi serveur")
    ap.add_argument("--source", default="0", help="fichier vidéo, ou index de caméra (défaut: 0)")
    ap.add_argument("--mode", choices=("line", "object"), default="object")
    ap.add_argument("--roi", default="0.4,0.4,0.2,0.2",
                    help="ROI d'amorçage, vidéo-normalisée : x,y,w,h")
    ap.add_argument("--frames", type=int, default=0, help="nombre de frames (0 = illimité)")
    ap.add_argument("--proc-w", type=int, default=PROC_W)
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO)
    x, y, bw, bh = (float(v) for v in args.roi.split(","))
    roi = {"x": x, "y": y, "w": bw, "h": bh}

    src = int(args.source) if args.source.isdigit() else args.source
    cap = cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit(f"Impossible d'ouvrir la source vidéo : {args.source}")

    engine = make_tracker(args.mode)
    started = False
    n = 0
    try:
        while args.frames == 0 or n < args.frames:
            ok, frame = cap.read()
            if not ok:
                break
            n += 1
            gray, pw, ph = to_gray(frame, args.proc_w)
            if not started:
                started = engine.init(gray, pw, ph, roi)
                print(f"frame {n:5d}  init={'OK' if started else 'échec'}")
                continue
            r = engine.update(gray, pw, ph)
            pt = f"({r.point['x']:.3f},{r.point['y']:.3f})" if r.point else "—"
            print(f"frame {n:5d}  {r.status:6s}  score={r.score:.2f}  angle={r.angle:6.1f}  point={pt}")
    finally:
        cap.release()


if __name__ == "__main__":
    _main()
