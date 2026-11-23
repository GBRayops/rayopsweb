"""Petit automate commun aux publishers RGB et ToF.

Le socket reste vivant pendant que le pipeline capteur est démonté. Le serveur
peut ainsi attendre un accusé *après* la libération effective de la caméra,
avant d'ouvrir l'enregistreur exclusif.

`Slot` (voir `server_link.py`) est un emplacement VERSIONNÉ : seul le dernier
état écrit part sur le fil, et une reconnexion ne renvoie que le `hello`. Un
accusé unique se perdrait donc à la première coupure, et le serveur attendrait
un `seq` qui ne reviendrait jamais. D'où `refresh()` : le dernier accusé est
RÉPÉTÉ, ce qui rend l'état du publisher auto-réparateur.
"""
import threading


class PublisherRecordingControl:
    def __init__(self, slot, role, boot_mode):
        self._slot = slot
        self.role = role
        self.boot_mode = boot_mode
        self._lock = threading.Lock()
        self._command = {"seq": 0, "action": "direct", "session": None, "anchorMs": None}
        self._event = threading.Event()
        self._last_ack = None
        self.ack("direct", mode=boot_mode, seq=0)

    def on_message(self, data):
        command = data.get("recording_command")
        if not isinstance(command, dict):
            return
        with self._lock:
            if int(command.get("seq", 0)) == int(self._command.get("seq", 0)):
                return
            self._command = dict(command)
            self._event.set()

    def command(self):
        with self._lock:
            return dict(self._command)

    def wait(self, timeout=0.1):
        self._event.wait(timeout)
        self._event.clear()
        return self.command()

    def ack(self, state, mode=None, session=None, error=None, seq=None):
        command = self.command()
        message = {
            "cmd": "recording_publisher_state", "role": self.role,
            "state": state, "mode": mode, "session": session,
            "seq": int(command.get("seq", 0) if seq is None else seq),
            "error": str(error) if error else None,
        }
        with self._lock:
            self._last_ack = message
        self._slot.publish(message)

    def refresh(self):
        """Republie le dernier accusé.

        Appelé à cadence lente par la boucle du publisher. Coût nul quand rien
        ne bouge (le slot écrase, le serveur réécrit le même état), et c'est ce
        qui remet le serveur d'aplomb après une reconnexion du socket.
        """
        with self._lock:
            message = self._last_ack
        if message is not None:
            self._slot.publish(dict(message))

