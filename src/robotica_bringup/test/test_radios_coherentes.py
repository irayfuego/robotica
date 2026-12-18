"""El explorador y Nav2 deben exigir la misma holgura alrededor del robot.

Si el explorador pide más que el planificador global, da por inalcanzables zonas que
Nav2 sí alcanza; si pide menos, manda metas que Nav2 rechaza. Se leen los ficheros
como texto para no depender de numpy, rclpy ni yaml.
"""
import ast
from pathlib import Path
import re
import unittest

RAIZ = Path(__file__).resolve().parents[1]


def _params_defecto():
    arbol = ast.parse((RAIZ / 'robotica_bringup' / 'explorador.py').read_text(encoding='utf-8'))
    for nodo in arbol.body:
        if isinstance(nodo, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == 'PARAMS_DEFECTO' for t in nodo.targets):
            return ast.literal_eval(nodo.value)
    raise AssertionError('PARAMS_DEFECTO no encontrado')


def _parametros_logica():
    arbol = ast.parse((RAIZ / 'robotica_bringup' / 'explorador_logica.py').read_text(encoding='utf-8'))
    for nodo in arbol.body:
        if isinstance(nodo, ast.ClassDef) and nodo.name == 'Parametros':
            return {n.target.id: ast.literal_eval(n.value) for n in nodo.body
                    if isinstance(n, ast.AnnAssign) and n.value is not None}
    raise AssertionError('Parametros no encontrado')


def _radio_costmap(nombre):
    texto = (RAIZ / 'config' / 'nav2_explorar.yaml').read_text(encoding='utf-8')
    i = texto.index('\n%s:' % nombre)
    m = re.search(r'^\s*robot_radius:\s*([0-9.]+)', texto[i:], re.M)
    return float(m.group(1))


class TestRadiosCoherentes(unittest.TestCase):
    def test_nodo_y_logica_iguales(self):
        nodo, logica = _params_defecto(), _parametros_logica()
        for clave in ('radio_robot', 'margen'):
            self.assertAlmostEqual(nodo[clave], logica[clave], msg=clave)

    def test_holgura_explorador_igual_a_nav2_global(self):
        p = _params_defecto()
        self.assertAlmostEqual(p['radio_robot'] + p['margen'], _radio_costmap('global_costmap'))

    def test_radio_explorador_igual_a_nav2_local(self):
        self.assertAlmostEqual(_params_defecto()['radio_robot'], _radio_costmap('local_costmap'))


if __name__ == '__main__':
    unittest.main()
