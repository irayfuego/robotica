"""Microbenchmark offline. Pase como argumento un lidar_deskew.py escalar."""
from array import array
from collections import deque
import math
from pathlib import Path
import platform
import random
import runpy
from statistics import median
import sys
import timeit

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from robotica_bringup import lidar_deskew as new


def measure(scalar_path):
    old = runpy.run_path(scalar_path)
    rng = random.Random(261216)
    stamp = 1_798_000_000.0
    beams = array("f", [rng.uniform(.2, 8) if i % 23 else float("inf") for i in range(400)])
    strength = array("f", [rng.randrange(30, 200) for _ in beams])
    mount = new.Mount(.1, -.04, math.pi/2)
    imu = deque((stamp-3.5+j*.02, .7*math.sin(j*.1)) for j in range(191))
    cases = [(stamp + i*.005, -(i % 23)*.001) for i in range(32)]
    scalar = old["timing"], old["yaw_deltas"], old["reproject"], True
    vector = new.timing, new.yaw_deltas, new.reproject, False

    def turn(implementation, t, phase):
        timing, yaw_deltas, reproject, use_list = implementation
        args = (t, .100, .00025, phase, -math.tau/400, 400, "first_ray", -1, -1)
        ref, seconds, keep = timing(*args)
        delta = yaw_deltas(list(imu) if use_list else imu, seconds, ref)
        return reproject(beams, strength, phase, args[4], .1, 10, delta, keep, mount)

    absolute_max = 0.0
    for t, phase in cases:
        a, ia = turn(scalar, t, phase)
        b, ib = turn(vector, t, phase)
        if ia != ib or any(math.isinf(x) != math.isinf(y) for x, y in zip(a, b)):
            raise AssertionError("Cambió la máscara de bins vacíos o la intensidad")
        absolute_max = max(absolute_max, max(abs(x-y) for x, y in zip(a, b) if math.isfinite(x)))
    if absolute_max >= .001:
        raise AssertionError("Diferencia mayor o igual a 1 mm")

    def batch(implementation):
        for t, phase in cases:
            turn(implementation, t, phase)

    old_times, new_times = [], []
    for _ in range(7):
        for implementation, readings in ((scalar, old_times), (vector, new_times)):
            seconds = timeit.timeit(lambda: batch(implementation), number=30)
            readings.append(seconds * 1e6 / (30*len(cases)))
    print(f"Python {platform.python_version()}, NumPy {np.__version__}, "
          f"{platform.platform()} [{platform.machine()}]")
    print(f"Diferencia máxima de rango {absolute_max:.3g} m; bins vacíos e intensidades idénticos.")
    for label, samples in (("Antes", old_times), ("Después", new_times)):
        print(f"{label}: mediana {median(samples):.2f} µs/vuelta, rango {min(samples):.2f}–{max(samples):.2f}")
    print(f"Aceleración: {median(old_times)/median(new_times):.2f}×")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Uso: python benchmark_lidar_deskew.py /ruta/lidar_deskew_escalar.py")
    measure(sys.argv[1])
