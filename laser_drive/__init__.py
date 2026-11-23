"""Pilotage du laser : protocole série du driver, émulateur et contrôleur de tir.

Le contrôleur (`laser_control.LaserController`) est le seul point d'entrée
utilisé par `server.py` ; il ne connaît que l'interface de `Sf6100Driver`.
"""
