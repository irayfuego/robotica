"""Pruebas de la lógica de exploración (numpy, sin rclpy)."""
import math
import os
import sys
import time
import unittest

import numpy as np

try:
    from robotica_bringup import explorador_logica as L
except ImportError:  # ejecución suelta: mismo directorio o ../robotica_bringup
    _aqui = os.path.dirname(os.path.abspath(__file__))
    for _d in (_aqui, os.path.join(_aqui, '..', 'robotica_bringup')):
        sys.path.insert(0, _d)
    import explorador_logica as L

RES = 0.05
P = L.Parametros()


def rejilla_desde(texto_o_array, res=RES, ox=0.0, oy=0.0):
    return L.Rejilla(np.asarray(texto_o_array, dtype=np.int8), res, ox, oy)


def vacia(alto, ancho, valor=-1):
    return np.full((alto, ancho), valor, dtype=np.int8)


def sala_conocida(alto=80, ancho=80):
    """Sala libre rodeada de muro, todo conocido."""
    d = vacia(alto, ancho, 0)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    return d


class TestRejilla(unittest.TestCase):
    def test_conversiones_origen_negativo(self):
        r = rejilla_desde(vacia(10, 20), ox=-5.0, oy=-2.0)
        self.assertEqual(r.mundo_a_celda(-5.0, -2.0), (0, 0))
        self.assertEqual(r.mundo_a_celda(-4.96, -1.96), (0, 0))
        f, c = r.mundo_a_celda(-4.0, -1.5)
        self.assertEqual((f, c), (10, 20))
        x, y = r.celda_a_mundo(3, 7)
        self.assertAlmostEqual(x, -5.0 + 7.5 * RES)
        self.assertAlmostEqual(y, -2.0 + 3.5 * RES)
        self.assertEqual(r.mundo_a_celda(x, y), (3, 7))

    def test_desde_occupancy_y_yaw(self):
        datos = list(range(-1, 5)) * 2   # 12 valores
        r = L.Rejilla.desde_occupancy(6, 2, 0.1, 1.0, 2.0, datos)
        self.assertEqual(r.data.shape, (2, 6))
        self.assertEqual(r.data[1, 0], -1)
        with self.assertRaises(ValueError):
            L.Rejilla.desde_occupancy(6, 2, 0.1, 1.0, 2.0, datos, origen_yaw=0.5)
        with self.assertRaises(ValueError):
            L.Rejilla.desde_occupancy(6, 3, 0.1, 1.0, 2.0, datos)

    def test_clasificacion(self):
        r = rejilla_desde(np.array([[0, 25, 26, 64, 65, 100, -1]], dtype=np.int8))
        self.assertEqual(r.libre(P).tolist(), [[True, True, False, False, False, False, False]])
        self.assertEqual(r.ocupado(P).tolist(), [[False, False, False, False, True, True, False]])
        self.assertEqual(r.desconocido(P).tolist(), [[False, False, True, True, False, False, True]])


class TestTransitable(unittest.TestCase):
    def _dos_salas(self, ancho_hueco_m):
        d = sala_conocida(60, 120)
        d[:, 60] = 100                       # tabique central
        n = int(round(ancho_hueco_m / RES))
        d[30 - n // 2:30 - n // 2 + n, 60] = 0
        return rejilla_desde(d)

    def test_paso_estrecho_bloqueado_y_ancho_libre(self):
        t_est = L.transitable(self._dos_salas(0.40), P.radio_robot, P.margen, P)
        t_anc = L.transitable(self._dos_salas(0.80), P.radio_robot, P.margen, P)
        self.assertFalse(t_est[30, 60])
        self.assertTrue(t_anc[30, 60])
        d_est = L.distancias_desde(t_est, (30, 20), RES)
        d_anc = L.distancias_desde(t_anc, (30, 20), RES)
        self.assertTrue(np.isinf(d_est[30, 100]))
        self.assertTrue(np.isfinite(d_anc[30, 100]))

    def test_desconocido_bloquea(self):
        d = sala_conocida(60, 60)
        d[20:40, 20:40] = -1
        t = L.transitable(rejilla_desde(d), P.radio_robot, P.margen, P)
        self.assertFalse(t[30, 30])
        self.assertFalse(t[30, 18])      # a 0,10 m del desconocido
        self.assertTrue(t[30, 8])

    def test_distancias_valor_y_snap(self):
        d = sala_conocida(80, 80)
        t = L.transitable(rejilla_desde(d), P.radio_robot, P.margen, P)
        dist = L.distancias_desde(t, (40, 20), RES)
        self.assertAlmostEqual(dist[40, 20], 0.0)
        self.assertAlmostEqual(dist[40, 30], 10 * RES)
        self.assertAlmostEqual(dist[50, 30], 10 * RES * math.sqrt(2), places=5)
        # Parte de una celda no transitable (pegada al muro): salta a la más cercana
        dist2 = L.distancias_desde(t, (40, 2), RES)
        self.assertTrue(np.isfinite(dist2).any())
        # Lejos de cualquier transitable: todo inf
        self.assertTrue(np.isinf(L.distancias_desde(np.zeros((10, 10), bool), (5, 5), RES)).all())


class TestFronteras(unittest.TestCase):
    def _mapa_dos_fronteras(self):
        d = sala_conocida(100, 100)
        d[:, 80:] = -1            # desconocido a la derecha: frontera larga (cols 79)
        d[0, :] = 100
        d[45:55, 79] = 100        # pared parcial
        d[10, 10:13] = 0          # nada especial
        # isla pequeña desconocida (1 celda) -> grupo pequeño
        d[70, 30] = -1
        return d

    def test_detecta_agrupa_y_descarta_pequenos(self):
        r = rejilla_desde(self._mapa_dos_fronteras())
        g = L.fronteras(r, 8, P)
        self.assertEqual(len(g), 2)       # arriba y abajo de la pared parcial
        self.assertTrue(all(x.tam >= 8 for x in g))
        g_todo = L.fronteras(r, 1, P)
        self.assertGreater(len(g_todo), len(g))
        # el grupo mayor es el de más celdas y su centroide está en la col ~79
        cx, cy = g[0].centroide
        self.assertAlmostEqual(cx, 79.5 * RES, delta=0.2)

    def test_sin_fronteras(self):
        r = rejilla_desde(sala_conocida())
        self.assertEqual(L.fronteras(r, 1, P), [])


def mundo_habitaciones(alto=160, ancho=240):
    """Casa sintética: dos salas grandes + sala lateral, tabiques con puertas de 1 m."""
    d = vacia(alto, ancho, 0)
    d[0, :] = d[-1, :] = d[:, 0] = d[:, -1] = 100
    d[:, 100][:] = 100
    d[60:80, 100] = 0            # puerta 1 m
    d[80, 100:] = 100
    d[80, 150:170] = 0           # puerta 1 m a la sala inferior derecha
    return d


def revelar(real, conocido, x, y, res, ox, oy, alcance=2.5, n_rayos=720):
    f0 = (y - oy) / res
    c0 = (x - ox) / res
    pasos = int(alcance / res)
    h, w = real.shape
    for a in np.linspace(0, 2 * math.pi, n_rayos, endpoint=False):
        dr, dc = math.sin(a), math.cos(a)
        for k in range(pasos + 1):
            f, c = int(round(f0 + dr * k)), int(round(c0 + dc * k))
            if not (0 <= f < h and 0 <= c < w):
                break
            conocido[f, c] = real[f, c]
            if real[f, c] >= 65:
                break


class TestElegirMeta(unittest.TestCase):
    def _mapa_parcial(self):
        real = mundo_habitaciones()
        conocido = vacia(*real.shape)
        revelar(real, conocido, 3.0, 4.0, RES, 0, 0)
        return real, conocido

    def test_sin_fronteras_motivo(self):
        r = rejilla_desde(sala_conocida())
        meta, motivo = L.elegir_meta(r, (2.0, 2.0, 0), (2.0, 2.0, 0), [], P)
        self.assertIsNone(meta)
        self.assertEqual(motivo, 'sin_fronteras')

    def test_elige_y_yaw_hacia_grupo(self):
        real, con = self._mapa_parcial()
        r = rejilla_desde(con)
        pose = (3.0, 4.0, 0.0)
        meta, motivo = L.elegir_meta(r, pose, pose, [], P)
        self.assertIsNotNone(meta, motivo)
        self.assertGreater(meta.n_fronteras, 0)
        self.assertGreaterEqual(math.hypot(meta.x - pose[0], meta.y - pose[1]), P.dist_min_meta)
        cx, cy = meta.centroide_grupo
        self.assertAlmostEqual(meta.yaw, math.atan2(cy - meta.y, cx - meta.x), places=6)
        # la meta es transitable y alcanzable
        t = L.transitable(r, P.radio_robot, P.margen, P)
        f, c = r.mundo_a_celda(meta.x, meta.y)
        self.assertTrue(t[f, c])

    def test_lista_negra(self):
        real, con = self._mapa_parcial()
        r = rejilla_desde(con)
        pose = (3.0, 4.0, 0.0)
        m1, _ = L.elegir_meta(r, pose, pose, [], P)
        m2, _ = L.elegir_meta(r, pose, pose, [(m1.x, m1.y)], P)
        self.assertIsNotNone(m2)
        self.assertGreaterEqual(math.hypot(m2.x - m1.x, m2.y - m1.y), P.radio_lista_negra)

    def test_alcanzabilidad_habitacion_separada(self):
        # Mapa con dos zonas conocidas, desconectadas por muro sólido: la frontera de la
        # zona aislada no es alcanzable.
        d = vacia(100, 200)
        d[10:90, 10:90] = 0
        d[10, 10:90] = d[89, 10:90] = d[10:90, 10] = 100
        d[10:90, 89] = 100
        d[10:90, 40:90] = 0
        d[10:90, 90] = -1        # frontera a la derecha de la sala A (desconocido)
        d[89, 40:90] = 100
        # sala B aislada con frontera propia
        d[30:70, 120:180] = 0
        d[30, 120:180] = d[69, 120:180] = 100
        d[30:70, 120] = 100
        d[30:70, 179] = -1       # su frontera: col 178
        r = rejilla_desde(d)
        pose = (1.5, 2.5, 0.0)
        meta, motivo = L.elegir_meta(r, pose, pose, [], P)
        self.assertIsNotNone(meta, motivo)
        self.assertLess(meta.x, 5.0)     # jamás elige la sala B (x>=6 m)

    def test_solo_inalcanzable(self):
        d = vacia(100, 200)
        d[10:90, 10:40] = 0
        d[10, 10:40] = d[89, 10:40] = d[10:90, 10] = d[10:90, 39] = 100   # cerrada
        d[30:70, 120:180] = 0
        d[30, 120:180] = d[69, 120:180] = d[30:70, 120] = 100
        d[30:70, 179] = -1
        r = rejilla_desde(d)
        pose = (1.5, 2.5, 0.0)
        meta, motivo = L.elegir_meta(r, pose, pose, [], P)
        self.assertIsNone(meta)
        self.assertEqual(motivo, 'sin_alcanzables')

    def test_prefiere_grupo_cercano_grande(self):
        # Sala larga con dos aperturas al desconocido: una grande y cercana, otra
        # pequeña y lejana.
        d = vacia(100, 300)
        d[10:90, 10:290] = 0
        d[10, 10:290] = d[89, 10:290] = d[10:90, 10] = d[10:90, 289] = 100
        d[30:70, 10] = -1       # apertura grande a la izquierda (frontera col 11)
        d[45:55, 289] = -1      # apertura pequeña a la derecha
        r = rejilla_desde(d)
        pose = (2.5, 2.5, 0.0)
        # Se coloca al robot cerca de la izquierda: x = 1.5 m
        pose = (1.5, 2.5, 0.0)
        meta, motivo = L.elegir_meta(r, pose, pose, [], P)
        self.assertIsNotNone(meta, motivo)
        self.assertLess(meta.x, 7.0)

    def test_reserva_limita(self):
        # Frontera lejana: con presupuesto corto no se elige.
        d = vacia(100, 400)
        d[10:90, 10:390] = 0
        d[10, 10:390] = d[89, 10:390] = d[10:90, 10] = 100
        d[10:90, 389] = -1          # frontera lejana (x ~ 19 m)
        d[10:90, 389 - 1] = 0
        r = rejilla_desde(d)
        pose = (1.0, 2.5, 0.0)
        casa = pose
        m_ok, _ = L.elegir_meta(r, pose, casa, [], P, presupuesto_m=100.0)
        self.assertIsNotNone(m_ok)
        m_no, motivo = L.elegir_meta(r, pose, casa, [], P, presupuesto_m=10.0)
        self.assertIsNone(m_no)
        self.assertEqual(motivo, 'sin_reserva')

    def test_grupos_ignorados(self):
        real, con = self._mapa_parcial()
        r = rejilla_desde(con)
        pose = (3.0, 4.0, 0.0)
        m1, _ = L.elegir_meta(r, pose, pose, [], P)
        ign = [m1.centroide_grupo]
        m2, _ = L.elegir_meta(r, pose, pose, [], P, grupos_ignorados=ign)
        if m2 is not None:
            self.assertGreaterEqual(math.hypot(m2.centroide_grupo[0] - ign[0][0],
                                               m2.centroide_grupo[1] - ign[0][1]),
                                    P.radio_lista_negra)

    def test_grupos_ignorados_con_radio(self):
        real, con = self._mapa_parcial()
        r = rejilla_desde(con)
        pose = (3.0, 4.0, 0.0)
        m1, _ = L.elegir_meta(r, pose, pose, [], P)
        cx, cy = m1.centroide_grupo
        # A 0,8 m del centroide: con el radio por defecto (0,5) no lo ignora; con 1,0 sí.
        cerca = (cx + 0.8, cy)
        todos = L.fronteras(r, P.min_frontera_celdas, P)
        m_def, _ = L.elegir_meta(r, pose, pose, [], P, grupos_ignorados=[cerca])
        self.assertIsNotNone(m_def)
        m_rad, mot = L.elegir_meta(r, pose, pose, [], P, grupos_ignorados=[cerca + (1.0,)])
        if m_rad is not None:
            self.assertGreaterEqual(math.hypot(m_rad.centroide_grupo[0] - cerca[0],
                                               m_rad.centroide_grupo[1] - cerca[1]), 1.0)
        else:
            self.assertTrue(len(todos) >= 1, mot)

    def test_tiempo_mapa_300(self):
        real = mundo_habitaciones(300, 300)
        # reescala simple: casa 300x300 con tabiques
        real = vacia(300, 300, 0)
        real[0, :] = real[-1, :] = real[:, 0] = real[:, -1] = 100
        for c in (100, 200):
            real[:, c] = 100
            real[120:150, c] = 0
        for f in (100, 200):
            real[f, :100] = 100
            real[f, 40:60] = 0
        real[150, 100:200] = 100
        real[150, 130:150] = 0
        con = vacia(300, 300)
        revelar(real, con, 2.5, 2.5, RES, 0, 0)
        revelar(real, con, 7.0, 7.0, RES, 0, 0)
        revelar(real, con, 12.0, 7.5, RES, 0, 0)
        r = rejilla_desde(con)
        pose = (7.0, 7.0, 0.0)
        t0 = time.perf_counter()
        meta, motivo = L.elegir_meta(r, pose, (2.5, 2.5, 0), [], P)
        dt = time.perf_counter() - t0
        print('\n[tiempo] elegir_meta 300x300: %.0f ms (meta=%s %s)' % (dt * 1000, meta is not None, motivo))
        self.assertIsNotNone(meta, motivo)
        self.assertLess(dt, 3.0)   # la meta en la Pi 4 es < 1 s; margen para PCs lentos


# ---------------------------------------------------------------------------
# Máquina de estados con "simulador" trivial
# ---------------------------------------------------------------------------
class Sim:
    """Robot que salta a la meta y revela un disco del plano real."""
    def __init__(self, real, x, y, res=RES):
        self.real = real
        self.con = vacia(*real.shape)
        self.res = res
        self.x, self.y, self.yaw = x, y, 0.0
        self.revelar()

    def revelar(self):
        revelar(self.real, self.con, self.x, self.y, self.res, 0.0, 0.0, n_rayos=360)

    def rejilla(self):
        return L.Rejilla(self.con.copy(), self.res, 0.0, 0.0)


def mundo_chico():
    real = vacia(100, 160, 0)           # 5 x 8 m
    real[0, :] = real[-1, :] = real[:, 0] = real[:, -1] = 100
    real[:, 80] = 100
    real[40:60, 80] = 0                 # puerta de 1 m
    return real


def ejecutar(maq, sim, t0=0.0, max_iter=300, cada=1.0, ok_fn=None):
    """Bucle: tick -> acciones -> el robot salta y la meta termina OK."""
    t = t0
    historial = []
    for _ in range(max_iter):
        t += cada
        acciones = maq.tick(t)
        historial.append(maq.estado)
        for a in acciones:
            if a[0] == 'enviar_meta':
                m = a[1]
                if ok_fn is not None and not ok_fn(m):
                    maq.resultado_meta(False, t)
                    continue
                sim.x, sim.y, sim.yaw = m.x, m.y, m.yaw
                sim.revelar()
                maq.pose(sim.x, sim.y, sim.yaw, t)
                maq.nuevo_mapa(sim.rejilla())
                maq.resultado_meta(True, t)
        if maq.estado in (L.TERMINADO, L.CANCELADO, L.FALLO):
            break
    return t, historial


class TestMaquina(unittest.TestCase):
    def _arrancar(self, **kw):
        sim = Sim(mundo_chico(), 1.0, 2.5)
        p = L.Parametros(**kw)
        m = L.MaquinaExploracion(p)
        m.nuevo_mapa(sim.rejilla())
        m.pose(sim.x, sim.y, sim.yaw, 0.0)
        self.assertEqual(m.iniciar((sim.x, sim.y, sim.yaw), 0.0), [])
        self.assertEqual(m.estado, L.ELIGIENDO)
        return m, sim

    def test_exploracion_completa_vuelve_a_casa(self):
        m, sim = self._arrancar()
        t, hist = ejecutar(m, sim)
        self.assertEqual(m.estado, L.TERMINADO, m.estado_dict())
        self.assertIn(L.NAVEGANDO, hist)
        self.assertIn(L.VOLVIENDO, hist)
        self.assertGreaterEqual(m.metas_ok, 2)
        self.assertLess(math.hypot(sim.x - 1.0, sim.y - 2.5), 0.3)   # casa alcanzada
        self.assertEqual(m.motivo, 'sin_fronteras')
        # exploró la sala de la derecha (x > 4 m)
        self.assertTrue((sim.con[:, 100:150] == 0).any())
        self.assertGreater(m.distancia_m, 3.0)
        d = m.estado_dict()
        for k in ('estado', 'motivo', 'metas_ok', 'metas_fallidas', 'distancia_m',
                  'fronteras_pendientes', 'tiempo_s', 'ms_eleccion'):
            self.assertIn(k, d)

    def test_sin_volver_al_final(self):
        m, sim = self._arrancar(volver_al_final=False)
        ejecutar(m, sim)
        self.assertEqual(m.estado, L.TERMINADO)
        self.assertEqual(m.motivo, 'sin_fronteras')

    def test_timeout_meta(self):
        m, sim = self._arrancar(timeout_meta_s=10.0, sin_progreso_s=1000.0)
        acc = m.tick(1.0)
        self.assertEqual(acc[0][0], 'enviar_meta')
        meta = acc[0][1]
        self.assertEqual(m.estado, L.NAVEGANDO)
        # Simula que se mueve algo (hay progreso) pero no llega
        for t in range(2, 11):
            m.pose(sim.x + 0.2 * t, sim.y, 0.0, float(t))
            self.assertEqual(m.tick(float(t)), [])
        acc = m.tick(12.0)
        self.assertEqual(acc, [('cancelar_meta',)])
        self.assertEqual(m.estado, L.ELIGIENDO)
        self.assertEqual(m.metas_fallidas, 1)
        self.assertIn((meta.x, meta.y), m.lista_negra)

    def test_sin_progreso(self):
        m, sim = self._arrancar(timeout_meta_s=1000.0, sin_progreso_s=30.0)
        m.tick(1.0)
        for t in (5.0, 20.0, 31.0):
            m.pose(sim.x, sim.y, 0.0, t)
            self.assertEqual(m.tick(t), [])
        m.pose(sim.x + 0.05, sim.y, 0.0, 32.0)      # < 0,10 m: no cuenta
        acc = m.tick(32.0)
        self.assertEqual(acc, [('cancelar_meta',)])
        self.assertEqual(m.estado, L.ELIGIENDO)
        self.assertEqual(m.motivo, 'sin_progreso')
        self.assertEqual(len(m.lista_negra), 1)

    def test_resultado_fallido_a_lista_negra(self):
        m, sim = self._arrancar()
        m.tick(1.0)
        self.assertEqual(m.resultado_meta(False, 20.0), [])   # tras 19 s: fallo real
        self.assertEqual(m.estado, L.ELIGIENDO)
        self.assertEqual(m.metas_fallidas, 1)
        self.assertEqual(len(m.lista_negra), 1)

    def test_fallo_rapido_no_castiga_y_espera(self):
        m, sim = self._arrancar()
        meta = m.tick(1.0)[0][1]
        self.assertEqual(m.resultado_meta(False, 1.5), [])     # rechazo inmediato
        self.assertEqual(m.motivo, 'fallo_rapido')
        self.assertEqual(m.metas_fallidas, 0)
        self.assertEqual(m.lista_negra, [])
        self.assertEqual(m.tick(3.0), [])                      # espera antes de reintentar
        acc = m.tick(1.5 + m.p.espera_reintento_s)
        self.assertEqual(acc[0][0], 'enviar_meta')
        self.assertAlmostEqual(acc[0][1].x, meta.x)            # la misma frontera
        # Tras max_fallos_rapidos seguidos, el siguiente rechazo ya cuenta como fallo
        t = 1.5 + m.p.espera_reintento_s
        for _ in range(m.p.max_fallos_rapidos - 1):
            m.resultado_meta(False, t + 0.5)
            t += 0.5 + m.p.espera_reintento_s
            self.assertEqual(m.tick(t)[0][0], 'enviar_meta')
        m.resultado_meta(False, t + 0.5)
        self.assertEqual(m.motivo, 'meta_fallida')
        self.assertEqual(m.metas_fallidas, 1)
        self.assertEqual(len(m.lista_negra), 1)

    def test_cancelar(self):
        m, sim = self._arrancar()
        m.tick(1.0)
        acc = m.cancelar(2.0)
        self.assertEqual(acc, [('cancelar_meta',)])
        self.assertEqual(m.estado, L.CANCELADO)
        self.assertEqual(m.tick(3.0), [])        # no vuelve sola
        self.assertEqual(m.estado, L.CANCELADO)

    def test_volver_solicitado(self):
        m, sim = self._arrancar()
        m.tick(1.0)
        m.pose(3.0, 2.5, 0.0, 2.0)
        acc = m.volver(3.0)
        self.assertEqual(acc[0], ('cancelar_meta',))
        self.assertEqual(acc[1][0], 'enviar_meta')
        self.assertAlmostEqual(acc[1][1].x, 1.0)
        self.assertEqual(m.estado, L.VOLVIENDO)
        self.assertEqual(m.motivo, 'volver_solicitado')
        m.resultado_meta(True, 10.0)
        self.assertEqual(m.estado, L.TERMINADO)

    def test_fallo_al_volver_reintenta_dos_veces(self):
        m, sim = self._arrancar()
        m.pose(4.0, 2.5, 0.0, 1.0)
        acc = m.volver(2.0)
        self.assertEqual([a[0] for a in acc], ['enviar_meta'])
        t = 2.0
        for i in range(2):
            t += 1.0
            self.assertEqual(m.resultado_meta(False, t), [])      # espera antes de reintentar
            self.assertEqual(m.estado, L.VOLVIENDO)
            self.assertEqual(m.tick(t + 1.0), [])                 # aún esperando
            t += m.p.espera_reintento_s
            acc = m.tick(t)
            self.assertEqual([a[0] for a in acc], ['enviar_meta'])
        self.assertEqual(m.resultado_meta(False, t + 1.0), [])
        self.assertEqual(m.estado, L.FALLO)
        self.assertEqual(m.motivo, 'fallo_al_volver')

    def test_limite_tiempo_vuelve(self):
        m, sim = self._arrancar(tiempo_max_s=50.0)
        m.pose(2.0, 2.5, 0.0, 1.0)
        m.tick(1.0)
        acc = m.tick(60.0)
        self.assertEqual(acc[0], ('cancelar_meta',))
        self.assertEqual(m.estado, L.VOLVIENDO)
        self.assertEqual(m.motivo, 'tiempo_max')

    def test_limite_distancia_vuelve(self):
        m, sim = self._arrancar(distancia_max_m=2.0)
        m.tick(1.0)
        m.pose(2.0, 2.5, 0.0, 2.0)
        m.pose(5.0, 2.5, 0.0, 3.0)           # 4 m recorridos
        m.tick(4.0)
        self.assertEqual(m.estado, L.VOLVIENDO)
        self.assertEqual(m.motivo, 'distancia_max')

    def test_replanifica_si_frontera_explorada(self):
        m, sim = self._arrancar(replanificar_s=5.0)
        acc = m.tick(1.0)
        self.assertEqual(m.estado, L.NAVEGANDO)
        # Mapa nuevo ya totalmente conocido: la frontera de la meta desaparece
        m.nuevo_mapa(rejilla_desde(mundo_chico()))
        self.assertEqual(m.tick(3.0), [])                # aún no toca replanificar
        acc = m.tick(7.0)
        self.assertEqual(acc, [('cancelar_meta',)])
        self.assertEqual(m.estado, L.ELIGIENDO)
        self.assertEqual(m.metas_fallidas, 0)
        acc = m.tick(8.0)                                # sin fronteras: vuelve a casa
        self.assertEqual(m.motivo, 'sin_fronteras')

    def test_reintento_en_casa_inmediato(self):
        # Si ya está en casa al terminar de explorar, termina sin enviar meta
        m, sim = self._arrancar()
        ejecutar(m, sim)
        self.assertEqual(m.estado, L.TERMINADO)

    def test_iniciar_dos_veces_ignorado(self):
        m, sim = self._arrancar()
        self.assertEqual(m.iniciar((0, 0, 0), 5.0), [])
        self.assertEqual(m.casa[0], 1.0)

    def test_aparca_frontera_con_fallos_y_segunda_pasada(self):
        vistos = []
        metas = iter([(3.0, 2.5), (3.3, 2.6), (3.1, 2.4), (3.2, 2.5)])

        def elegir(rej, pose, casa, ln, p, presupuesto, ign):
            vistos.append(list(ign))
            if any(len(q) > 2 and math.hypot(q[0] - 3.0, q[1] - 2.5) < q[2] for q in ign):
                return None, 'sin_fronteras'
            try:
                cx, cy = next(metas)
            except StopIteration:
                return None, 'sin_fronteras'
            return L.Meta(cx, cy, 0.0, centroide_grupo=(cx, cy), n_fronteras=1), 'ok'

        sim = Sim(mundo_chico(), 1.0, 2.5)
        m = L.MaquinaExploracion(L.Parametros(), elegir=elegir)
        m.nuevo_mapa(sim.rejilla())
        m.pose(sim.x, sim.y, 0.0, 0.0)
        m.iniciar((sim.x, sim.y, 0.0), 0.0)
        t = 0.0
        for _ in range(2):                         # dos fallos en la misma frontera
            t += 1.0
            self.assertEqual(m.tick(t)[0][0], 'enviar_meta')
            t += 20.0
            m.resultado_meta(False, t)
        self.assertEqual(m.estado_dict()['aparcados'], 1)
        t += 1.0
        self.assertEqual(m.tick(t), [])            # aparcada -> segunda pasada
        self.assertEqual(m.motivo, 'segunda_pasada')
        self.assertTrue(m.segunda_pasada)
        self.assertEqual(m.estado, L.ELIGIENDO)
        for _ in range(2):                         # segunda oportunidad: vuelve a fallar
            t += 1.0
            self.assertEqual(m.tick(t)[0][0], 'enviar_meta')
            t += 20.0
            m.resultado_meta(False, t)
        t += 1.0
        m.tick(t)                                  # ya no hay más pasadas: vuelve a casa
        # (ya está en casa, así que termina sin pasar por «volviendo»)
        self.assertIn(m.estado, (L.VOLVIENDO, L.TERMINADO), m.estado_dict())
        self.assertEqual(m.motivo, 'sin_fronteras')
        self.assertEqual(m.metas_fallidas, 4)
        self.assertEqual(len(vistos), 6)            # 2 + 1 + 2 + 1 elecciones

    def test_fallar_externo(self):
        m, sim = self._arrancar()
        m.fallar('servidor_nav2_no_disponible', 1.0)
        self.assertEqual(m.estado, L.FALLO)
        self.assertEqual(m.estado_dict()['motivo'], 'servidor_nav2_no_disponible')


if __name__ == '__main__':
    unittest.main()
