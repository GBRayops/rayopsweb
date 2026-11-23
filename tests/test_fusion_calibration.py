"""Tests de `fusion_calibration.py` — `python -m unittest tests.test_fusion_calibration`.

**Bibliothèque standard uniquement.** Ce fichier est le seul test du dépôt qui doit
tourner partout, y compris sur un poste **sans opencv, sans numpy et sans caméra** :
c'est ce qui garantit que le chemin de chargement de l'étalonnage reste vérifiable
là où on développe la fusion, c'est-à-dire sur un PC sans Jetson.

Le dépôt n'avait aucune convention de test (ni pytest, ni vitest) ; `unittest` est
retenu parce qu'il n'ajoute aucune dépendance.
"""
import json
import os
import shutil
import struct
import tempfile
import unittest
from unittest import mock

from calib import fusion_calibration as fc

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # racine du dépôt
SAMPLE_DIR = os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion")
SAMPLE_XML = os.path.join(SAMPLE_DIR, "calibration_25579706_22474043.xml")

# Artefact au format d'ORIGINE : les six nœuds du sample Basler, sans aucune des
# métadonnées ajoutées. Sert à vérifier le repli de résolution — c'est exactement ce
# que produisaient les versions antérieures de `calibration.py`, et un déploiement
# existant peut encore en avoir un sur le disque.
LEGACY_XML = """<?xml version="1.0"?>
<opencv_storage>
<colorCameraMatrix type_id="opencv-matrix">
  <rows>3</rows>
  <cols>3</cols>
  <dt>d</dt>
  <data>
    830.61931016108304 0. 680.94526574279348 0. 830.61931016108304
    490.61355604031024 0. 0. 1.</data></colorCameraMatrix>
<colorDistortion type_id="opencv-matrix">
  <rows>1</rows>
  <cols>5</cols>
  <dt>d</dt>
  <data>
    -0.35122090603874684 0.26560280442035611 0. 0. 0.</data></colorDistortion>
<blazeCameraMatrix type_id="opencv-matrix">
  <rows>3</rows>
  <cols>3</cols>
  <dt>f</dt>
  <data>
    513.148071 0. 343.154602 0. 513.148071 229.769165 0. 0. 1.</data></blazeCameraMatrix>
<blazeDistortion type_id="opencv-matrix">
  <rows>1</rows>
  <cols>5</cols>
  <dt>f</dt>
  <data>
    0. 0. 0. 0. 0.</data></blazeDistortion>
<rotation type_id="opencv-matrix">
  <rows>3</rows>
  <cols>3</cols>
  <dt>d</dt>
  <data>
    0.99991962758098485 0.012420768505468416 0.0025422210836607609
    -0.012331377469726817 0.99939285852556015 -0.03258606232438549
    -0.0029454215324396693 0.032552094215936175 0.99946570008887892</data></rotation>
<translation type_id="opencv-matrix">
  <rows>3</rows>
  <cols>1</cols>
  <dt>d</dt>
  <data>
    -46.813258099772661 4.952756218972536 -16.834294857418353</data></translation>
</opencv_storage>
"""


def fake_png(path, width, height):
    """PNG minimal valide pour `png_size` : signature + en-tête IHDR.

    `png_size` ne lit que les 24 premiers octets, donc pas besoin d'une vraie image —
    et le test reste indépendant des fixtures versionnées.
    """
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(struct.pack(">I", 13))
        f.write(b"IHDR")
        f.write(struct.pack(">II", width, height))


class TempDirCase(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp(prefix="rayops-calib-")
        self.addCleanup(shutil.rmtree, self.dir, True)

    def write(self, name, text):
        path = os.path.join(self.dir, name)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        return path


class TestParseFileStorage(unittest.TestCase):
    """Le parseur stdlib doit lire ce qu'OpenCV écrit, guillemets compris."""

    @classmethod
    def setUpClass(cls):
        cls.nodes = fc.parse_filestorage(SAMPLE_XML)

    def test_matrices_ont_la_bonne_forme(self):
        self.assertEqual(len(self.nodes["colorCameraMatrix"]), 3)
        self.assertEqual(len(self.nodes["colorCameraMatrix"][0]), 3)
        self.assertEqual(len(self.nodes["colorDistortion"]), 1)
        self.assertEqual(len(self.nodes["colorDistortion"][0]), 5)
        # (3,1) et non (1,3) : `translation` est un vecteur COLONNE dans FileStorage.
        self.assertEqual(len(self.nodes["translation"]), 3)
        self.assertEqual(len(self.nodes["translation"][0]), 1)

    def test_valeurs_flottantes(self):
        m = self.nodes["colorCameraMatrix"]
        self.assertAlmostEqual(m[0][0], 830.619, places=2)
        self.assertAlmostEqual(m[0][2], 680.945, places=2)
        # Les littéraux `0.` et `1.` d'OpenCV doivent se lire sans erreur.
        self.assertEqual(m[2][2], 1.0)
        self.assertEqual(m[0][1], 0.0)

    def test_matrice_dt_f_lue_comme_dt_d(self):
        # `blazeCameraMatrix` est en float32 dans le fichier ; le parseur ne doit pas
        # se soucier du `dt`, seulement des nombres.
        self.assertAlmostEqual(self.nodes["blazeCameraMatrix"][0][0], 513.148, places=2)

    def test_chaines_desentourees_de_guillemets(self):
        # LE piège du format : OpenCV écrit <blazeSerial>"25579706"</blazeSerial>.
        # Sans retirer les guillemets, aucune comparaison de série ne peut réussir.
        self.assertEqual(self.nodes["blazeSerial"], "25579706")
        self.assertEqual(self.nodes["colorDeviceId"], "22474043")
        self.assertNotIn('"', str(self.nodes["blazeSerial"]))
        self.assertTrue(self.nodes["calibFlags"].startswith("CALIB_"))

    def test_pas_de_date_inventee(self):
        # L'artefact versionné a été ANNOTÉ après coup (annotate_calibration.py) :
        # ses matrices sont celles d'Ariel, mais on ne sait pas quand il les a
        # produites. Y écrire la date du jour serait un mensonge sur la provenance,
        # donc `createdAt` est délibérément absent et l'interface affichera
        # « inconnue ». Ce test verrouille ce choix : si quelqu'un ajoute une date
        # générée, il doit le faire consciemment.
        self.assertNotIn("createdAt", self.nodes)
        self.assertIsNone(fc.load().to_json()["quality"]["created_at"])
        # En revanche la provenance des RMS, elle, est écrite noir sur blanc.
        self.assertIn("re-solve", self.nodes["rmsSource"])

    def test_scalaires_types(self):
        self.assertIsInstance(self.nodes["colorImageWidth"], int)
        self.assertEqual(self.nodes["colorImageWidth"], 1280)
        # Verrouille la correction la plus coûteuse du chantier : la résolution
        # d'étalonnage est 1280x1024, pas 1280x960. Se tromper décale cy de 32 px.
        self.assertEqual(self.nodes["colorImageHeight"], 1024)
        self.assertIsInstance(self.nodes["chessboardFieldSize"], float)
        self.assertEqual(self.nodes["chessboardFieldSize"], 40.0)
        self.assertIsInstance(self.nodes["calibFlags"], str)


class TestPngSize(unittest.TestCase):
    def test_fixture_reelle_est_1280x1024(self):
        png = os.path.join(SAMPLE_DIR, "color_0.png")
        if not os.path.exists(png):
            self.skipTest("fixtures d'étalonnage absentes")
        self.assertEqual(fc.png_size(png), (1280, 1024))

    def test_blaze_est_640x480(self):
        png = os.path.join(SAMPLE_DIR, "blaze_0.png")
        if not os.path.exists(png):
            self.skipTest("fixtures d'étalonnage absentes")
        self.assertEqual(fc.png_size(png), (640, 480))

    def test_refuse_un_non_png(self):
        with tempfile.NamedTemporaryFile(suffix=".png", delete=False) as f:
            f.write(b"ceci n'est pas une image, mais assez d'octets pour l'en-tete")
            path = f.name
        self.addCleanup(os.unlink, path)
        with self.assertRaises(fc.FusionCalibrationError):
            fc.png_size(path)


class TestArtefactsInvalides(TempDirCase):
    """Chaque forme de corruption doit donner `unreadable`, jamais une exception."""

    def load_dir(self):
        return fc.load(env_dir=self.dir)

    def test_xml_tronque(self):
        self.write("calibration_1_2.xml", LEGACY_XML[:400])
        cal = self.load_dir()
        self.assertEqual(cal.status, "unreadable")
        self.assertIn("XML illisible", cal.detail)

    def test_noeud_manquant(self):
        # On retire `translation` : sans elle il n'y a pas d'extrinsèque du tout, et
        # aucune valeur par défaut ne serait honnête.
        text = LEGACY_XML[:LEGACY_XML.index("<translation")] + "</opencv_storage>\n"
        self.write("calibration_1_2.xml", text)
        cal = self.load_dir()
        self.assertEqual(cal.status, "unreadable")
        self.assertIn("translation", cal.detail)

    def test_rows_cols_incoherents(self):
        # 3x3 annoncé, une valeur retirée : c'est ce qui arrive avec un fichier coupé
        # en plein <data>, et sans ce contrôle la matrice serait remplie de travers
        # SANS erreur — le nuage se décalerait silencieusement.
        text = LEGACY_XML.replace(
            "0.99991962758098485 0.012420768505468416 0.0025422210836607609",
            "0.99991962758098485 0.012420768505468416")
        self.write("calibration_1_2.xml", text)
        cal = self.load_dir()
        self.assertEqual(cal.status, "unreadable")
        self.assertIn("8 valeurs", cal.detail)

    def test_rotation_qui_nest_pas_une_rotation(self):
        text = LEGACY_XML.replace("0.99939285852556015", "0.5")
        self.write("calibration_1_2.xml", text)
        cal = self.load_dir()
        self.assertEqual(cal.status, "unreadable")
        self.assertIn("rotation", cal.detail)

    def test_racine_inattendue(self):
        self.write("calibration_1_2.xml", "<?xml version=\"1.0\"?><autre/>")
        self.assertEqual(self.load_dir().status, "unreadable")

    def test_fichier_trop_gros(self):
        self.write("calibration_1_2.xml", LEGACY_XML + "<!--" + "x" * 20000 + "-->")
        cal = self.load_dir()
        self.assertEqual(cal.status, "unreadable")
        self.assertIn("gros", cal.detail)

    def test_valeur_non_numerique(self):
        text = LEGACY_XML.replace("-46.813258099772661", "quarante-six")
        self.write("calibration_1_2.xml", text)
        self.assertEqual(self.load_dir().status, "unreadable")


class TestStatuts(TempDirCase):
    def test_disabled(self):
        cal = fc.load(enabled=False)
        self.assertEqual(cal.status, "disabled")
        self.assertEqual(cal.to_json()["status"], "disabled")

    def test_repertoire_dexecution_vide_retombe_sur_lechantillon(self):
        # Comportement VOULU, pas un accident : un répertoire d'exécution vide doit
        # retomber sur l'échantillon versionné. C'est ce qui fait marcher le mode
        # rejeu sur un poste vierge, sans copie manuelle de fichier.
        cal = fc.load(env_dir=self.dir)
        self.assertEqual(cal.status, "ok")
        self.assertEqual(cal.source, "sample")
        self.assertIn("sample_calibration", cal.warnings)

    def test_missing_quand_il_ny_a_rien_nulle_part(self):
        # `_ROOT` est déplacé pour que NI le répertoire d'exécution NI l'échantillon
        # n'existent — le seul cas où « aucun étalonnage » est vraiment atteignable
        # dans ce dépôt, puisque l'échantillon y est versionné.
        with mock.patch.object(fc, "_ROOT", self.dir):
            cal = fc.load()
        self.assertEqual(cal.status, "missing")
        self.assertEqual(cal.source, "none")
        self.assertIn("aucun calibration_*.xml", cal.detail)

    def test_missing_chemin_explicite_inexistant(self):
        # Un chemin explicite qui échoue est une ERREUR de configuration, pas une
        # occasion de retomber sur l'échantillon du dépôt : sinon on croirait avoir
        # chargé son propre étalonnage alors qu'on utilise celui d'un autre montage.
        absent = os.path.join(self.dir, "pas-la.xml")
        cal = fc.load(env_file=absent)
        self.assertEqual(cal.status, "missing")
        self.assertEqual(cal.source, "missing_explicit")
        self.assertIn("pas-la.xml", cal.detail)

    def test_ok_sur_lartefact_versionne(self):
        cal = fc.load()
        self.assertEqual(cal.status, "ok")
        self.assertEqual(cal.source, "sample")
        self.assertEqual(cal.blaze_serial, "25579706")
        self.assertEqual(cal.color_size, (1280, 1024))

    def test_mismatch_de_serie_blaze(self):
        cal = fc.load()
        block = cal.to_json(depth_hello={"serial": "99999999", "fx": 513.148071,
                                         "cx": 343.154602, "cy": 229.769165})
        # Refus, pas avertissement : l'extrinsèque d'un autre montage produit un
        # recalage plausible et faux, ce qui est pire que pas de recalage du tout.
        self.assertEqual(block["status"], "mismatch")
        self.assertEqual(block["mismatch"]["expected"], "25579706")
        self.assertEqual(block["mismatch"]["received"], "99999999")

    def test_serie_blaze_concordante_reste_ok(self):
        block = fc.load().to_json(depth_hello={"serial": "25579706", "fx": 513.148071,
                                               "cx": 343.154602, "cy": 229.769165})
        self.assertEqual(block["status"], "ok")
        self.assertNotIn("blaze_intrinsics_mismatch", block["warnings"])

    def test_degraded_si_taille_couleur_introuvable(self):
        # Artefact d'origine ET aucun color_*.png voisin : on ne devine pas.
        self.write("calibration_1_2.xml", LEGACY_XML)
        cal = fc.load(env_dir=self.dir)
        self.assertEqual(cal.status, "degraded")
        self.assertIn("color_size_unknown", cal.warnings)
        self.assertIsNone(cal.color_size)


class TestAvertissements(TempDirCase):
    def test_artefact_versionne_declenche_high_rms_et_low_coverage(self):
        # Les deux défauts MESURÉS de l'étalonnage livré : RMS stéréo 2,585 px pour un
        # seuil de 1,5, et couverture radiale 55,9 % pour une cible de 60 %. Ce test
        # est là pour que la disparition de ces avertissements soit remarquée — soit
        # parce qu'on a refait un meilleur étalonnage, soit parce qu'on a cassé le
        # contrôle.
        cal = fc.load()
        self.assertIn("high_rms", cal.warnings)
        self.assertIn("low_coverage", cal.warnings)
        self.assertIn("sample_calibration", cal.warnings)
        self.assertGreater(cal.nodes["rmsStereo"], fc.MAX_RMS_STEREO_PX)
        self.assertLess(cal.nodes["coverageRadialPct"], fc.MIN_COVERAGE_RADIAL_PCT)

    def test_repli_de_taille_par_en_tete_png(self):
        self.write("calibration_1_2.xml", LEGACY_XML)
        fake_png(os.path.join(self.dir, "color_0.png"), 1280, 1024)
        cal = fc.load(env_dir=self.dir)
        self.assertEqual(cal.status, "ok")
        self.assertIn("color_size_from_png", cal.warnings)
        self.assertEqual(cal.color_size, (1280, 1024))

    def test_repli_png_respecte_une_autre_resolution(self):
        # Le repli doit LIRE la taille, pas supposer 1280x1024.
        self.write("calibration_1_2.xml", LEGACY_XML)
        fake_png(os.path.join(self.dir, "color_0.png"), 1280, 960)
        self.assertEqual(fc.load(env_dir=self.dir).color_size, (1280, 960))

    def test_quality_unknown_sur_artefact_dorigine(self):
        self.write("calibration_1_2.xml", LEGACY_XML)
        fake_png(os.path.join(self.dir, "color_0.png"), 1280, 1024)
        cal = fc.load(env_dir=self.dir)
        self.assertIn("quality_unknown", cal.warnings)
        self.assertIsNone(cal.to_json()["quality"]["rms_stereo_px"])

    def test_candidats_ambigus(self):
        self.write("calibration_1_2.xml", LEGACY_XML)
        self.write("calibration_3_4.xml", LEGACY_XML)
        cal = fc.load(env_dir=self.dir)
        self.assertIn("ambiguous_candidates", cal.warnings)

    def test_selection_par_numero_de_serie(self):
        self.write("calibration_1_2.xml", LEGACY_XML)
        self.write("calibration_3_4.xml", LEGACY_XML)
        _, _, candidates = fc.discover_path(env_dir=self.dir, blaze_serial="3")
        self.assertEqual(len(candidates), 1)
        self.assertTrue(os.path.basename(candidates[0]).startswith("calibration_3_"))

    def test_size_mismatch_flux_vs_etalonnage(self):
        block = fc.load().to_json(color_geom={"width": 1920, "height": 1080,
                                              "serial": "22474043"})
        self.assertIn("size_mismatch", block["warnings"])

    def test_color_serial_mismatch_est_un_avertissement_pas_un_refus(self):
        # Le nom de fichier encode `DeviceID`, le publisher rapporte
        # `DeviceSerialNumber` : les deux coïncident habituellement sur les GigE
        # Basler mais ce n'est pas garanti. Bloquer sur une déduction non vérifiée
        # serait pire que prévenir.
        block = fc.load().to_json(color_geom={"width": 1280, "height": 1024,
                                              "serial": "00000000"})
        self.assertIn("color_serial_mismatch", block["warnings"])
        self.assertEqual(block["status"], "ok")

    def test_derive_des_intrinseques_blaze(self):
        # Un changement de binning/ROI sur la blaze INVALIDE l'extrinsèque : les
        # intrinsèques reçues dans chaque frame doivent correspondre à celles
        # étalonnées.
        block = fc.load().to_json(depth_hello={"serial": "25579706", "fx": 513.148071,
                                               "cx": 320.0, "cy": 240.0})
        self.assertIn("blaze_intrinsics_mismatch", block["warnings"])
        self.assertGreater(block["blaze_drift_px"], fc.MAX_BLAZE_INTRINSICS_DRIFT_PX)

    def test_intrinseques_a_zero_ne_sont_pas_une_derive(self):
        # Un publisher qui n'a pas encore lu ses nœuds annonce des zéros : c'est une
        # absence d'information, pas un désaccord.
        block = fc.load().to_json(depth_hello={"serial": "25579706", "fx": 0.0,
                                               "cx": 0.0, "cy": 0.0})
        self.assertNotIn("blaze_intrinsics_mismatch", block["warnings"])


class TestContratJson(unittest.TestCase):
    """Le jeu de clés est le CONTRAT avec le frontend : il ne bouge pas par accident."""

    @classmethod
    def setUpClass(cls):
        cls.block = fc.load().to_json(
            color_geom={"width": 1280, "height": 1024, "serial": "22474043",
                        "offset_x": 0, "offset_y": 0},
            depth_hello={"serial": "25579706", "fx": 513.148071,
                         "cx": 343.154602, "cy": 229.769165})

    def test_clefs_de_premier_niveau(self):
        self.assertEqual(set(self.block), {
            "status", "rev", "source", "path", "schema", "color", "depth",
            "extrinsics", "quality", "chessboard", "devices", "depth_scale_mm",
            "baseline_mm", "tilt_deg", "stream", "warnings",
        })

    def test_clefs_camera(self):
        for key in ("color", "depth"):
            self.assertEqual(set(self.block[key]), {
                "width", "height", "fx", "fy", "cx", "cy", "dist", "dist_model"})
            # Toujours 5 coefficients, même quand les tangentiels sont nuls : le
            # modèle transporté reste général.
            self.assertEqual(len(self.block[key]["dist"]), 5)

    def test_extrinseques_portent_leur_sens_et_leur_unite(self):
        ext = self.block["extrinsics"]
        # Le garde-fou contre l'inversion : le sens est une donnée, pas une convention.
        self.assertEqual(ext["from"], "depth")
        self.assertEqual(ext["to"], "color")
        self.assertTrue(ext["row_major"])
        self.assertEqual(len(ext["rotation"]), 3)
        self.assertEqual(len(ext["rotation"][0]), 3)
        # `translation_mm` est un vecteur plat de 3, pas la colonne (3,1) du XML.
        self.assertEqual(len(ext["translation_mm"]), 3)
        self.assertAlmostEqual(ext["translation_mm"][0], -46.81, places=1)

    def test_entierement_serialisable_en_json(self):
        # Une valeur numpy ou un objet égaré ferait planter le broadcast de
        # `depth_state` pour TOUS les onglets, pas seulement pour la fusion.
        round_trip = json.loads(json.dumps(self.block))
        self.assertEqual(round_trip["status"], "ok")

    def test_grandeurs_de_lecture_doperateur(self):
        # ~47 mm entre les deux optiques, ~1,9 deg de bascule : les deux chiffres
        # affichés par le panneau FUSION.
        self.assertAlmostEqual(self.block["baseline_mm"], 49.8, places=0)
        self.assertLess(self.block["tilt_deg"], 3.0)
        self.assertGreater(self.block["tilt_deg"], 1.0)

    def test_statuts_degrades_restent_lisibles(self):
        # Un bloc `missing` doit rester exploitable par le frontend sans planter sur
        # une clé absente.
        block = fc.load(env_file=os.path.join(tempfile.gettempdir(), "absent.xml")).to_json()
        self.assertEqual(set(block), {"status", "rev", "source", "path", "detail",
                                      "warnings"})


if __name__ == "__main__":
    unittest.main()
