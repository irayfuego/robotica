"""Pruebas simuladas de map_versions y del panel (sin ROS ni Pi).

Ejecutar:  python -m unittest discover -s deploy/tests -v
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
import map_versions as mv  # noqa: E402

PGM = b"P5\n4 3\n255\n" + bytes(12)
YAML_OK = ("image: %s.pgm\nmode: trinary\nresolution: 0.05\n"
           "origin: [-1.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


class FakeRunner:
    """Ejecutor falso: escribe (o no) los ficheros y devuelve codigos a voluntad."""

    def __init__(self, saver_rc=0, saver_files=True, pgm=PGM, yaml=None,
                 service_listed=True, call_rc=0, call_out="requester: making request\nresult=0",
                 graph_files=True, timeout_on=None):
        self.__dict__.update(locals())
        self.calls = []

    def __call__(self, argv, timeout):
        self.calls.append(list(argv))
        if self.timeout_on and self.timeout_on in argv:
            return mv.TIMEOUT, "timeout tras %ss" % timeout
        if "map_saver_cli" in argv:
            prefix = argv[argv.index("-f") + 1]
            name = os.path.basename(prefix)
            if self.saver_files:
                with open(prefix + ".pgm", "wb") as f:
                    f.write(self.pgm)
                with open(prefix + ".yaml", "w") as f:
                    f.write((self.yaml or YAML_OK) % name if "%s" in (self.yaml or YAML_OK) else self.yaml)
            return self.saver_rc, "[ERROR] algo" if self.saver_rc else "Map saved"
        if argv[:3] == ["ros2", "service", "list"]:
            return 0, "/other\n" + (mv.SERIALIZE_SERVICE if self.service_listed else "") + "\n"
        if argv[:3] == ["ros2", "service", "call"]:
            if self.graph_files and self.call_rc == 0:
                prefix = argv[-1].split("'")[1]
                for e in ("posegraph", "data"):
                    with open("%s.%s" % (prefix, e), "wb") as f:
                        f.write(b"grafo")
            return self.call_rc, self.call_out
        if argv[0] == "dpkg-query":
            return 0, "2.8.5-1noble"
        return 1, "comando inesperado"


class SaveTests(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.clock = lambda: 1797400000.0  # fija: fuerza colisiones de nombre

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def save(self, runner, label="casa", note=""):
        return mv.save_version(self.d, label, note, runner, clock=self.clock, mode="mapping")

    def entries(self):
        return sorted(os.listdir(self.d))

    def test_exito_completo(self):
        code, msg = self.save(FakeRunner(), "Mi casa!", "salon")
        self.assertEqual(code, mv.OK, msg)
        (name,) = self.entries()
        self.assertTrue(mv.VERSION_RE.match(name) and name.endswith("_Micasa"))
        for e in ("yaml", "pgm", "posegraph", "data"):
            self.assertTrue(os.path.isfile(os.path.join(self.d, name, "%s.%s" % (name, e))))
        info = json.load(open(os.path.join(self.d, name, "info.json")))
        self.assertEqual(info["estado"], "completo")
        self.assertEqual(info["nota"], "salon")
        self.assertEqual(info["slam_toolbox"], "2.8.5-1noble")
        self.assertEqual(info["mapa"]["ancho"], 4)

    def test_saver_falla_con_pareja_antigua(self):
        with open(os.path.join(self.d, "casa.yaml"), "w") as f:
            f.write(YAML_OK % "casa")
        with open(os.path.join(self.d, "casa.pgm"), "wb") as f:
            f.write(PGM)
        code, msg = self.save(FakeRunner(saver_rc=42, saver_files=False))
        self.assertEqual(code, mv.ERROR)
        self.assertIn("42", msg)
        self.assertEqual(self.entries(), ["casa.pgm", "casa.yaml"])  # nada promovido ni temporal
        self.assertEqual(open(os.path.join(self.d, "casa.pgm"), "rb").read(), PGM)

    def test_saver_ok_sin_ficheros(self):
        code, msg = self.save(FakeRunner(saver_files=False))
        self.assertEqual(code, mv.ERROR)
        self.assertEqual(self.entries(), [])

    def test_pgm_truncado(self):
        code, msg = self.save(FakeRunner(pgm=PGM[:-5]))
        self.assertEqual(code, mv.ERROR)
        self.assertIn("truncado", msg)
        self.assertEqual(self.entries(), [])

    def test_yaml_image_absoluto_u_otro_sitio(self):
        for y in ("image: /tmp/otro.pgm\n", "image: otro.pgm\n"):
            code, msg = self.save(FakeRunner(yaml=y + YAML_OK.split("\n", 1)[1]))
            self.assertEqual(code, mv.ERROR, y)
            self.assertEqual(self.entries(), [])

    def test_yaml_resolucion_u_origen_malos(self):
        for y in (YAML_OK.replace("0.05", "0"), YAML_OK.replace("[-1.0, -2.0, 0.0]", "[1, 2]"),
                  YAML_OK.replace("trinary", "raro"), YAML_OK.replace("0.25", "0.9")):
            self.assertEqual(self.save(FakeRunner(yaml=y))[0], mv.ERROR)
        self.assertEqual(self.entries(), [])

    def test_grafo_servicio_ausente(self):
        code, msg = self.save(FakeRunner(service_listed=False))
        self.assertEqual(code, mv.PARCIAL)
        self.assertIn("grafo NO guardado", msg)
        self.assertIn("no disponible", msg)
        (name,) = self.entries()
        info = json.load(open(os.path.join(self.d, name, "info.json")))
        self.assertEqual(info["estado"], "parcial")
        self.assertFalse(info["guardado"]["grafo"])
        self.assertTrue(os.path.isfile(os.path.join(self.d, name, name + ".yaml")))

    def test_grafo_result_distinto_de_cero(self):
        code, msg = self.save(FakeRunner(call_out="result=255", graph_files=False))
        self.assertEqual(code, mv.PARCIAL)
        self.assertIn("255", msg)

    def test_grafo_ficheros_no_creados(self):
        code, msg = self.save(FakeRunner(graph_files=False))
        self.assertEqual(code, mv.PARCIAL)
        self.assertIn("posegraph", msg)

    def test_mismo_segundo_misma_etiqueta(self):
        r1, r2 = self.save(FakeRunner()), self.save(FakeRunner())
        self.assertEqual((r1[0], r2[0]), (mv.OK, mv.OK))
        names = self.entries()
        self.assertEqual(len(names), 2)
        self.assertNotEqual(names[0], names[1])
        self.assertTrue(os.path.isfile(os.path.join(self.d, names[0], names[0] + ".pgm")))

    def test_timeout_saver(self):
        code, msg = self.save(FakeRunner(timeout_on="map_saver_cli"))
        self.assertEqual(code, mv.ERROR)
        self.assertIn("timeout", msg)
        self.assertEqual(self.entries(), [])

    def test_timeout_grafo_es_parcial(self):
        code, msg = self.save(FakeRunner(timeout_on="call"))
        self.assertEqual(code, mv.PARCIAL)
        self.assertIn("timeout", msg)

    def test_tmp_privado_y_sin_residuos_si_excepcion(self):
        def boom(argv, timeout):
            raise RuntimeError("kaboom")
        code, msg = self.save(boom)
        self.assertEqual(code, mv.ERROR)
        self.assertEqual(self.entries(), [])

    def test_comandos_ros_sin_pipeline(self):
        r = FakeRunner()
        self.save(r)
        saver = [c for c in r.calls if "map_saver_cli" in c][0]
        self.assertEqual(saver[:4], ["ros2", "run", "nav2_map_server", "map_saver_cli"])
        self.assertIn("--fmt", saver)
        self.assertEqual(saver[saver.index("--fmt") + 1], "pgm")
        # La espera de /map debe ser holgada (por defecto 2 s, falla a menudo).
        ros_args = saver[saver.index("--ros-args"):]
        self.assertEqual(ros_args, ["--ros-args", "-p", "save_map_timeout:=10.0"])
        self.assertLess(mv.MAP_WAIT_S + 5, mv.MAP_SAVER_TIMEOUT)
        listado = [c for c in r.calls if c[:3] == ["ros2", "service", "list"]][0]
        self.assertEqual(listado[-3:], ["--no-daemon", "--spin-time", str(mv.DISCOVERY_SPIN_S)])

    def test_tipos_de_servicio(self):
        out = ("/slam_toolbox/deserialize_map [slam_toolbox/srv/DeserializePoseGraph]\n"
               "/a [x/srv/Y]\nbasura\n/b [z/srv/W] extra")
        self.assertEqual(mv._service_types(out), {
            "/slam_toolbox/deserialize_map": "slam_toolbox/srv/DeserializePoseGraph", "/a": "x/srv/Y"})

    def test_entorno_ros(self):
        env = mv.ros_env("/ws", {"ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_LOCALHOST_ONLY": "1", "X": "y"})
        self.assertNotIn("ROS_AUTOMATIC_DISCOVERY_RANGE", env)
        self.assertNotIn("ROS_LOCALHOST_ONLY", env)
        self.assertEqual(env["ROS_STATIC_PEERS"], "127.0.0.1")
        self.assertEqual(env["FASTRTPS_DEFAULT_PROFILES_FILE"], "/ws/deploy/config/fastdds_local.xml")
        self.assertEqual(env["X"], "y")


class ListTests(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        for n in ("casa_final", "viejo"):
            open(os.path.join(self.d, n + ".yaml"), "w").write(YAML_OK % n)
            open(os.path.join(self.d, n + ".pgm"), "wb").write(PGM)
        open(os.path.join(self.d, "dummy.yaml"), "w").write("x: 1\n")
        mv.save_version(self.d, "casa", "n", FakeRunner(), clock=lambda: 1797400000.0)
        mv.save_version(self.d, "parc", "", FakeRunner(service_listed=False), clock=lambda: 1797400100.0)
        self.v = [n for n in os.listdir(self.d) if mv.VERSION_RE.match(n)]
        self.vfull = [n for n in self.v if n.endswith("_casa")][0]
        self.vpart = [n for n in self.v if n.endswith("_parc")][0]

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def active(self, name):
        y = mv.yaml_path(self.d, name)
        return y

    def test_listado_mixto(self):
        items = mv.list_maps(self.d, self.active("casa_final"))
        names = [i["name"] for i in items]
        self.assertEqual(names[:2], sorted(self.v, reverse=True))
        self.assertEqual(names[2:], ["casa_final", "viejo"])
        by = {i["name"]: i for i in items}
        self.assertEqual(by[self.vfull]["estado"], "completo")
        self.assertTrue(by[self.vfull]["grafo"])
        self.assertEqual(by[self.vpart]["estado"], "parcial")
        self.assertFalse(by[self.vpart]["grafo"])
        self.assertTrue(by["casa_final"]["activo"])
        self.assertIn("posegraph", by[self.vfull]["ficheros"])
        self.assertEqual(by["viejo"]["ficheros"], ["yaml", "pgm"])

    def test_activar(self):
        mf = os.path.join(self.d, "robot_map")
        self.assertEqual(mv.activate(self.d, self.vfull, mf)[0], mv.OK)
        self.assertEqual(open(mf).read().strip(),
                         os.path.join(self.d, self.vfull, self.vfull + ".yaml"))
        self.assertEqual(mv.activate(self.d, "viejo", mf)[0], mv.OK)
        self.assertEqual(mv.activate(self.d, "noexiste", mf)[0], mv.ERROR)

    def test_borrar_a_papelera(self):
        act = self.active(self.vfull)
        self.assertEqual(mv.delete(self.d, self.vfull, act)[0], mv.ERROR)   # activa
        self.assertTrue(os.path.isdir(os.path.join(self.d, self.vfull)))
        self.assertEqual(mv.delete(self.d, self.vpart, act)[0], mv.OK)
        self.assertFalse(os.path.exists(os.path.join(self.d, self.vpart)))
        self.assertTrue(os.path.isfile(os.path.join(self.d, ".papelera", self.vpart, self.vpart + ".yaml")))
        self.assertEqual(mv.delete(self.d, "viejo", act)[0], mv.OK)
        self.assertFalse(os.path.exists(os.path.join(self.d, "viejo.yaml")))
        self.assertTrue(os.path.isfile(os.path.join(self.d, ".papelera", "viejo", "viejo.pgm")))
        # la papelera no aparece en el listado
        self.assertNotIn(self.vpart, [i["name"] for i in mv.list_maps(self.d, act)])

    def test_ids_maliciosos(self):
        for bad in ("..", "../etc", "a/b", "/etc/passwd", "", ".papelera", "casa_final/../viejo",
                    "..\\x", None, "viejo.yaml", self.vfull + "/.."):
            self.assertIsNone(mv.resolve(self.d, bad), bad)
            self.assertIsNone(mv.file_path(self.d, bad, "yaml"), bad)
            self.assertEqual(mv.delete(self.d, bad, "")[0], mv.ERROR)
            self.assertEqual(mv.activate(self.d, bad, os.path.join(self.d, "m"))[0], mv.ERROR)
        self.assertIsNone(mv.file_path(self.d, self.vfull, "../x"))
        self.assertIsNone(mv.file_path(self.d, "viejo", "posegraph"))   # solo versiones
        self.assertTrue(mv.file_path(self.d, self.vfull, "posegraph"))
        self.assertTrue(mv.file_path(self.d, self.vfull, "json").endswith("info.json"))

    def test_nota(self):
        self.assertEqual(mv.set_note(self.d, self.vfull, "pasillo")[0], mv.OK)
        self.assertEqual(mv.list_maps(self.d, "")[[i["name"] for i in mv.list_maps(self.d, "")].index(self.vfull)]["nota"], "pasillo")
        self.assertEqual(mv.set_note(self.d, "viejo", "x")[0], mv.ERROR)


class PanelImportTest(unittest.TestCase):
    def test_importa_y_acciones(self):
        import importlib
        d = tempfile.mkdtemp()
        try:
            panel = importlib.import_module("robot_panel")
            panel.MAPS_DIR = d
            panel.MAP_FILE = os.path.join(d, "robot_map")
            open(os.path.join(d, "viejo.yaml"), "w").write(YAML_OK % "viejo")
            open(os.path.join(d, "viejo.pgm"), "wb").write(PGM)
            code, out = panel.do_action("maps_list", "")
            self.assertEqual(code, 0)
            self.assertEqual(json.loads(out)[0]["name"], "viejo")
            self.assertEqual(panel.do_action("set_active_map", "../x")[0], 1)
            self.assertEqual(panel.do_action("set_active_map", "viejo")[0], 0)
            self.assertEqual(panel.do_action("delete_map", "viejo")[0], 1)   # activo
            self.assertEqual(panel.do_action("save_map", "{malformado")[0], 1)
            self.assertIn("map_versions", panel.PAGE.replace("save_map", "map_versions"))
        finally:
            shutil.rmtree(d, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
