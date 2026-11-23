"""Horodatage encodé en pixels, partagé par toutes les pistes vidéo.

Un bloc noir/blanc par bit de l'horodatage courant (modulo TS_MOD), dessiné
dans le coin supérieur gauche de chaque frame. Lu côté navigateur par
`decodeTimestamp` dans `static/app.js` pour calculer une latence mesurée de
bout en bout — identique quelle que soit la source vidéo (mire de test ou
vraie caméra).
"""
import time

TS_BITS = 24
TS_MOD = 1 << TS_BITS
BLOCK_SIZE = 28
BLOCK_MARGIN = 4
BLOCK_X0 = 20
BLOCK_Y0 = 90


def draw_timestamp(img):
    now_ms = int(time.time() * 1000)
    ts = now_ms % TS_MOD
    for i in range(TS_BITS):
        bit = (ts >> (TS_BITS - 1 - i)) & 1
        color = (255, 255, 255) if bit else (0, 0, 0)
        x0 = BLOCK_X0 + i * (BLOCK_SIZE + BLOCK_MARGIN)
        img[BLOCK_Y0:BLOCK_Y0 + BLOCK_SIZE, x0:x0 + BLOCK_SIZE] = color
    return img
