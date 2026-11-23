"""Bibliothèque sûre des enregistrements RayOps.

Ce module ne connaît ni aiohttp ni les publishers. Il borne tous les accès au
répertoire configuré, écrit de façon atomique et traite les ZIP dans une zone
temporaire avant de rendre une session visible.

BIBLIOTHÈQUE STANDARD UNIQUEMENT : `server.py` l'importe, et ce process
n'importe ni cv2 ni numpy. La vérification, qui a besoin des deux, part donc en
sous-process (`record_worker.py verify`), exactement comme le solveur
d'étalonnage.
"""
from __future__ import annotations

import hashlib
import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path, PurePosixPath
from typing import Callable

from record_replay import recording_format as fmt


MAX_IMPORT_BYTES = int(os.environ.get("RECORDING_MAX_IMPORT_BYTES", str(30 * 1024**3)))
CHUNK = 1024 * 1024
VERIFY_TIMEOUT_S = 600.0
_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # ce module est dans record_replay/
# Cache d'export : voir `RecordingLibrary._evict_exports`.
EXPORT_CACHE_KEEP = int(os.environ.get("RECORDING_EXPORT_CACHE_KEEP", "2"))
EXPORT_CACHE_BYTES = int(os.environ.get("RECORDING_EXPORT_CACHE_BYTES", str(40 * 1024**3)))


class LibraryError(RuntimeError):
    pass


def _run_verify(session_path: Path) -> dict:
    """Vérifie une session via `record_worker.py`, et rend son verdict."""
    # Comme MODULE, depuis la racine du dépôt : lancé par son chemin, le dossier
    # du worker deviendrait sys.path[0] et les paquets du dépôt seraient
    # introuvables.
    command = [sys.executable, "-m", "record_replay.record_worker",
               "verify", "--session", str(session_path)]
    try:
        done = subprocess.run(command, capture_output=True, text=True, cwd=_REPO_ROOT,
                              timeout=VERIFY_TIMEOUT_S)
    except subprocess.TimeoutExpired as exc:
        raise LibraryError("délai dépassé pendant la vérification") from exc
    except OSError as exc:
        raise LibraryError(f"vérificateur introuvable: {exc}") from exc
    for line in reversed((done.stdout or "").splitlines()):
        try:
            message = json.loads(line)
        except ValueError:
            continue
        if message.get("event") == "done":
            return message["verdict"]
        if message.get("event") == "error":
            raise LibraryError(message.get("message") or "vérification échouée")
    raise LibraryError("le vérificateur n'a rien rapporté")


def _dir_size(path: Path) -> int:
    total = 0
    for item in path.rglob("*"):
        if item.is_file() and not item.is_symlink():
            total += item.stat().st_size
    return total


def _atomic_json(path: Path, value: dict) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("w", encoding="utf-8") as handle:
        json.dump(value, handle, indent=2, ensure_ascii=False)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, path)


class RecordingLibrary:
    """Bibliothèque montée PARESSEUSEMENT.

    `__init__` ne touche pas le disque : `RECORD_DIR` peut être un partage
    réseau injoignable, et une panne de stockage ne doit pas empêcher le
    serveur de démarrer ni le reste de l'interface de fonctionner. Les
    répertoires sont créés au premier accès réel, par `_ensure()`.
    """

    def __init__(self, root: str | os.PathLike[str]):
        self.root = Path(root)
        self.imports = self.root / ".imports"
        self.exports = self.root / ".exports"
        self._ready = False
        # Une session terminée est immuable : mémoriser sa taille évite de
        # reparcourir toute l'arborescence à chaque diffusion d'état.
        self._size_cache: dict[str, tuple[int, int]] = {}

    def _ensure(self) -> Path:
        if not self._ready:
            try:
                self.root = Path(self.root).resolve()
                self.root.mkdir(parents=True, exist_ok=True)
                self.imports = self.root / ".imports"
                self.exports = self.root / ".exports"
                self.imports.mkdir(exist_ok=True)
                self.exports.mkdir(exist_ok=True)
            except (OSError, ValueError) as exc:
                # ValueError : un chemin syntaxiquement impossible (octet nul,
                # lettre de lecteur absente) n'est pas une panne du serveur.
                raise LibraryError(f"stockage indisponible ({self.root}): {exc}") from exc
            self._ready = True
        return self.root

    def _cached_size(self, path: Path) -> int:
        try:
            stamp = path.stat().st_mtime_ns
        except OSError:
            return 0
        cached = self._size_cache.get(path.name)
        if cached is not None and cached[0] == stamp:
            return cached[1]
        size = _dir_size(path)
        self._size_cache[path.name] = (stamp, size)
        return size

    def storage(self) -> dict:
        try:
            usage = shutil.disk_usage(self._ensure())
        except (LibraryError, OSError, ValueError) as exc:
            # Un stockage absent est un ÉTAT à afficher, pas une panne du
            # serveur : le panneau doit pouvoir dire pourquoi il est vide.
            return {"path": str(self.root), "freeBytes": 0, "totalBytes": 0,
                    "kind": "unavailable", "error": str(exc)}
        return {
            "path": str(self.root),
            "freeBytes": usage.free,
            "totalBytes": usage.total,
            "kind": "network" if self._looks_networked() else "local",
        }

    def _looks_networked(self) -> bool:
        # Purement informatif. Un montage réseau reste un chemin normal pour
        # Python; le vrai garde-fou est le test de débit avant capture.
        text = str(self.root)
        if os.name == "nt":
            return text.startswith("\\\\")
        try:
            mounts = Path("/proc/mounts").read_text(encoding="utf-8").splitlines()
            best = (0, "")
            for line in mounts:
                parts = line.split()
                if len(parts) >= 3 and text.startswith(parts[1]) and len(parts[1]) > best[0]:
                    best = (len(parts[1]), parts[2])
            return best[1] in {"nfs", "nfs4", "cifs", "smb3", "sshfs", "fuse.sshfs"}
        except OSError:
            return False

    def _session(self, session_id: str) -> Path:
        root = self._ensure()
        if not session_id or session_id in {".", ".."} or Path(session_id).name != session_id:
            raise LibraryError("identifiant de session invalide")
        path = (root / session_id).resolve()
        if path.parent != root or not path.is_dir():
            raise LibraryError("session introuvable")
        if not (path / fmt.MANIFEST_NAME).is_file():
            raise LibraryError("manifeste absent")
        return path

    def describe(self, path: Path, verify: bool = False) -> dict:
        try:
            manifest = json.loads((path / fmt.MANIFEST_NAME).read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise LibraryError(f"manifeste illisible: {exc}") from exc
        sensors = manifest.get("sensors") or {}
        complete = bool(sensors.get("rgb") and sensors.get("depth"))
        verdict = manifest.get("library_verdict") or {"status": "unknown", "errors": 0, "warnings": 0}
        if verify:
            verdict = self.verify(path.name)
            manifest = json.loads((path / fmt.MANIFEST_NAME).read_text(encoding="utf-8"))
        preview = next((name for name in ("preview_rgb.jpg", "preview_depth.png")
                        if (path / name).is_file()), None)
        return {
            "id": path.name,
            "note": str(manifest.get("note") or ""),
            "createdIso": manifest.get("created_iso"),
            "durationMs": float(manifest.get("duration_ms") or 0),
            "sizeBytes": self._cached_size(path),
            "format": manifest.get("format"),
            "sensors": sorted(sensors),
            "sensorInfo": sensors,
            "complete": complete,
            "fake": bool(manifest.get("fake")),
            "interrupted": bool(manifest.get("interrupted")),
            "calibration": manifest.get("calibration"),
            "verdict": verdict,
            "replayable": complete and verdict.get("status") in {"ok", "warning"}
                          and verdict.get("errors", 0) == 0,
            "previewUrl": f"/api/recordings/{path.name}/preview" if preview else None,
        }

    def list(self) -> list[dict]:
        rows = []
        try:
            entries = list(self._ensure().iterdir())
        except (LibraryError, OSError, ValueError):
            return rows
        for path in entries:
            if path.name.startswith(".") or not path.is_dir() or not (path / fmt.MANIFEST_NAME).is_file():
                continue
            try:
                rows.append(self.describe(path))
            except LibraryError:
                continue
        rows.sort(key=lambda row: (row.get("createdIso") or "", row["id"]), reverse=True)
        return rows

    def get(self, session_id: str) -> dict:
        return self.describe(self._session(session_id))

    def path(self, session_id: str) -> Path:
        return self._session(session_id)

    def preview(self, session_id: str) -> Path:
        path = self._session(session_id)
        for name in ("preview_rgb.jpg", "preview_depth.png"):
            candidate = path / name
            if candidate.is_file():
                return candidate
        raise LibraryError("aperçu absent")

    def rename(self, session_id: str, note: str) -> dict:
        note = str(note).strip()[:160]
        path = self._session(session_id)
        manifest_path = path / fmt.MANIFEST_NAME
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["note"] = note
        _atomic_json(manifest_path, manifest)
        self._invalidate_export(session_id)
        return self.describe(path)

    def verify(self, session_id: str) -> dict:
        path = self._session(session_id)
        verdict = _run_verify(path)
        manifest_path = path / fmt.MANIFEST_NAME
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["library_verdict"] = verdict
        _atomic_json(manifest_path, manifest)
        self._invalidate_export(session_id)
        return verdict

    def delete(self, session_id: str) -> None:
        path = self._session(session_id)
        # La résolution ci-dessus garantit que la cible est un enfant direct.
        shutil.rmtree(path)
        self._size_cache.pop(session_id, None)
        self._invalidate_export(session_id)

    def _fingerprint(self, path: Path) -> str:
        digest = hashlib.sha256()
        for item in sorted(p for p in path.rglob("*") if p.is_file()):
            rel = item.relative_to(path).as_posix()
            st = item.stat()
            digest.update(rel.encode("utf-8"))
            digest.update(f"{st.st_size}:{st.st_mtime_ns}".encode("ascii"))
        return digest.hexdigest()[:16]

    def _invalidate_export(self, session_id: str) -> None:
        # Pas de `glob` : un `[`, `?` ou `*` dans un identifiant de session y
        # serait interprété comme un motif et raterait la cible.
        prefix = session_id + "-"
        for item in self.exports.iterdir() if self.exports.is_dir() else ():
            if item.name.startswith(prefix) and item.suffix == ".zip":
                item.unlink(missing_ok=True)

    def _evict_exports(self, keep: Path | None = None) -> None:
        """Borne le cache d'export.

        Un ZIP d'export pèse autant que la session : sans éviction, le cache
        double l'empreinte disque de tout ce qui a été téléchargé une fois, et
        `_check_disk` avant capture ne le voit pas venir. On garde donc les
        `EXPORT_CACHE_KEEP` plus récents, et jamais plus que
        `EXPORT_CACHE_BYTES` au total.
        """
        archives = sorted((p for p in self.exports.iterdir() if p.suffix == ".zip"),
                          key=lambda p: p.stat().st_mtime, reverse=True)
        total = 0
        for rank, item in enumerate(archives):
            total += item.stat().st_size
            if item == keep:
                continue
            if rank >= EXPORT_CACHE_KEEP or total > EXPORT_CACHE_BYTES:
                item.unlink(missing_ok=True)

    def export(self, session_id: str, progress: Callable[[int, int], None] | None = None) -> Path:
        source = self._session(session_id)
        fingerprint = self._fingerprint(source)
        target = self.exports / f"{session_id}-{fingerprint}.zip"
        if target.is_file():
            # Rafraîchir la date : le cache est évincé du plus ancien au plus
            # récent, et une archive qu'on ressert vient d'être utilisée.
            os.utime(target, None)
            return target
        self._invalidate_export(session_id)
        tmp = target.with_suffix(".zip.partial")
        files = [p for p in source.rglob("*") if p.is_file() and not p.is_symlink()]
        total = sum(p.stat().st_size for p in files)
        done = 0
        try:
            # ZIP_STORED évite de recompresser FFV1 et rend l'export prévisible.
            with zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_STORED,
                                 allowZip64=True) as archive:
                for item in files:
                    arcname = f"{session_id}/{item.relative_to(source).as_posix()}"
                    with item.open("rb") as src, archive.open(arcname, "w", force_zip64=True) as dst:
                        while True:
                            chunk = src.read(CHUNK)
                            if not chunk:
                                break
                            dst.write(chunk)
                            done += len(chunk)
                            if progress:
                                progress(done, total)
            os.replace(tmp, target)
            self._evict_exports(keep=target)
            return target
        finally:
            tmp.unlink(missing_ok=True)

    @staticmethod
    def _safe_members(archive: zipfile.ZipFile) -> tuple[str, list[zipfile.ZipInfo], int]:
        members = archive.infolist()
        if not members or len(members) > 10000:
            raise LibraryError("archive vide ou trop de fichiers")
        seen = set()
        roots = set()
        total = 0
        safe = []
        for info in members:
            posix = PurePosixPath(info.filename.replace("\\", "/"))
            if posix.is_absolute() or ".." in posix.parts or not posix.parts:
                raise LibraryError("chemin dangereux dans l'archive")
            if info.filename in seen:
                raise LibraryError("fichier dupliqué dans l'archive")
            seen.add(info.filename)
            mode = info.external_attr >> 16
            if stat.S_ISLNK(mode):
                raise LibraryError("liens symboliques interdits")
            roots.add(posix.parts[0])
            total += int(info.file_size)
            if total > MAX_IMPORT_BYTES:
                raise LibraryError("archive décompressée trop volumineuse")
            safe.append(info)
        if len(roots) != 1:
            raise LibraryError("l'archive doit contenir une seule session")
        return next(iter(roots)), safe, total

    def import_zip(self, zip_path: str | os.PathLike[str],
                   progress: Callable[[int, int], None] | None = None) -> dict:
        root = self._ensure()
        stage = Path(tempfile.mkdtemp(prefix="extract-", dir=self.imports))
        try:
            with zipfile.ZipFile(zip_path, "r", allowZip64=True) as archive:
                root_name, members, total = self._safe_members(archive)
                free = shutil.disk_usage(root).free
                if free < total * 2:
                    raise LibraryError("espace disque insuffisant pour importer et vérifier")
                done = 0
                for info in members:
                    rel = PurePosixPath(info.filename.replace("\\", "/"))
                    destination = stage.joinpath(*rel.parts)
                    if info.is_dir():
                        destination.mkdir(parents=True, exist_ok=True)
                        continue
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    with archive.open(info) as src, destination.open("wb") as dst:
                        while True:
                            chunk = src.read(CHUNK)
                            if not chunk:
                                break
                            dst.write(chunk)
                            done += len(chunk)
                            if progress:
                                progress(done, total)
            extracted = stage / root_name
            if not (extracted / fmt.MANIFEST_NAME).is_file():
                raise LibraryError("session.json absent")
            manifest = json.loads((extracted / fmt.MANIFEST_NAME).read_text(encoding="utf-8"))
            if manifest.get("format") != fmt.FORMAT_ID:
                raise LibraryError("format d'enregistrement incompatible")
            sensors = manifest.get("sensors") or {}
            if not sensors.get("rgb") or not sensors.get("depth"):
                raise LibraryError("les pistes RGB et ToF sont obligatoires")
            verdict = _run_verify(extracted)
            if verdict.get("errors"):
                raise LibraryError(f"validation échouée: {verdict['errors']} erreur(s)")
            base = root_name if Path(root_name).name == root_name else "import"
            session_id = base
            suffix = 1
            while (root / session_id).exists():
                suffix += 1
                session_id = f"{base}-{suffix}"
            manifest["library_verdict"] = verdict
            _atomic_json(extracted / fmt.MANIFEST_NAME, manifest)
            os.replace(extracted, root / session_id)
            return self.get(session_id)
        except (zipfile.BadZipFile, OSError, ValueError) as exc:
            # `LibraryError` hérite de `RuntimeError` : elle n'est PAS capturée
            # ici et remonte telle quelle, avec son message déjà lisible.
            raise LibraryError(f"archive invalide: {exc}") from exc
        finally:
            shutil.rmtree(stage, ignore_errors=True)
