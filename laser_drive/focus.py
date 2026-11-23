"""Point d'accroche du futur axe de focale (axe Z) du laser.

La profondeur de tir sert déjà à viser (parallaxe tourelle, voir
`turret_target` dans server.py) ; elle pilotera aussi la focale une fois l'axe
monté. D'ici là, rien ne bouge : on journalise la consigne pour qu'elle soit
traçable. Appelé HORS tir uniquement — le contrôleur refuse tout changement de
profondeur pendant une émission.
"""
import logging

logger = logging.getLogger("laser.focus")


def set_focus_depth_mm(depth_mm: float) -> None:
    logger.info("[SIMULÉ] Focale laser -> %.0f mm (aucun axe Z monté)", depth_mm)
