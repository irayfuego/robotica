"""Host-side motor command interlock for the RRC Lite."""
import math


ZERO = (0.0, 0.0, 0.0)
CMD_TIMEOUT_S = 0.25
CMD_MAX_AGE_NS = 200_000_000
CMD_FUTURE_NS = 25_000_000
IMU_MAX_AGE_S = 0.15
TURN_REQUEST_RAD_S = 0.30
TURN_MEASURED_RAD_S = 0.08
TURN_BLOCK_S = 0.60
CONTROL_PERIOD_S = 0.02
# La RRC no confirma las órdenes y en el pasado se perdían paradas sueltas:
# tras cada parada se repite el cero dos veces más, separadas 100 ms.
ZERO_REPEATS = 2
ZERO_REPEAT_S = 0.10


class MotorGuard:
    def __init__(self, board, kinematics, log_warning, max_rps, accel_rps_s, turn_check=True):
        self.board = board
        self.kinematics = kinematics
        self.log_warning = log_warning
        self.max_rps = max_rps
        self.accel_rps_s = accel_rps_s
        self.target = self.applied = ZERO
        self.last_stamp = 0
        self.fault_stamp = 0
        self.last_command = 0.0
        self.last_tick = None
        self.imu = None
        self.turn_since = None
        self.locked = True
        self.stop_pending = False
        # False solo para pruebas con las ruedas en el aire (la base no gira).
        self.turn_check = turn_check
        self.zero_repeats = 0
        self.zero_due = None

    def _send_zero(self):
        self.target = self.applied = ZERO
        self.turn_since = None
        try:
            self.board.stop_motors()
        except (OSError, ValueError) as exc:
            if not self.stop_pending:
                self.log_warning(f'Parada serie fallida; se reintentará: {exc}')
            self.stop_pending = True
        else:
            self.stop_pending = False
            self.zero_repeats = ZERO_REPEATS
            self.zero_due = None

    def _repeat_zero(self, now, ros_ns):
        if self.stop_pending or self.zero_repeats <= 0:
            return
        if self.zero_due is None:
            self.zero_due = now + ZERO_REPEAT_S
            return
        if now < self.zero_due:
            return
        self.zero_repeats -= 1
        self.zero_due = now + ZERO_REPEAT_S
        try:
            self.board.stop_motors()
        except (OSError, ValueError) as exc:
            self.fault(f'fallo serie repitiendo la parada: {exc}', ros_ns)

    def fault(self, reason, ros_ns):
        report = not self.locked
        self.locked = True
        self.fault_stamp = max(self.fault_stamp, ros_ns)
        self._send_zero()
        if report:
            self.log_warning(f'Motores bloqueados: {reason}. Requiere una orden cero nueva.')

    def update_imu(self, received_at, yaw_rate):
        if math.isfinite(yaw_rate):
            self.imu = (received_at, yaw_rate)
        else:
            self.imu = None

    def _imu_fresh(self, now):
        return self.imu is not None and 0 <= now - self.imu[0] <= IMU_MAX_AGE_S

    def _expire(self, now, ros_ns):
        if self.target != ZERO:
            if now - self.last_command >= CMD_TIMEOUT_S:
                self.fault('watchdog sin orden reciente', ros_ns)
                return True
            if not self._imu_fresh(now):
                self.fault('IMU caducada o inválida', ros_ns)
                return True
        return False

    def command(self, twist, stamp, ros_ns, now, *, explicit_zero=False):
        self._expire(now, ros_ns)
        age = ros_ns - stamp
        fresh = stamp > self.last_stamp and -CMD_FUTURE_NS <= age <= CMD_MAX_AGE_NS
        if not all(math.isfinite(value) for value in twist):
            self.fault('orden no finita', ros_ns)
            return
        if twist == ZERO:
            if not fresh:
                self.fault('orden cero atrasada o repetida', ros_ns)
                return
            self.last_stamp = stamp
            self._send_zero()
            if self.stop_pending:
                self.fault('fallo serie enviando cero', ros_ns)
            elif explicit_zero and stamp > self.fault_stamp and self._imu_fresh(now):
                self.locked = False
            return
        if not fresh:
            return
        self.last_stamp = stamp
        if self.locked:
            return
        if not self._imu_fresh(now):
            self.fault('IMU caducada o inválida', ros_ns)
            return
        self.target = twist
        self.last_command = now

    def tick(self, now, ros_ns):
        last_tick = self.last_tick
        self.last_tick = now
        if self._expire(now, ros_ns):
            return
        if self.locked or self.target == ZERO:
            self._repeat_zero(now, ros_ns)
        if self.locked:
            if self.stop_pending:
                self._send_zero()
            return
        if self.target == ZERO:
            return

        if (self.turn_check and abs(self.applied[2]) >= TURN_REQUEST_RAD_S
                and abs(self.imu[1]) <= TURN_MEASURED_RAD_S):
            if self.turn_since is None:
                self.turn_since = now
            elif now - self.turn_since >= TURN_BLOCK_S:
                self.fault('consigna de giro sin giro medido', ros_ns)
                return
        else:
            self.turn_since = None

        # Escalar toda la consigna conserva la curvatura. La rampa limita
        # el cambio máximo de una rueda y no acumula tiempo durante un atasco.
        speeds = self.kinematics.cmd_vel_to_motor_rps(*self.target)
        peak = max(abs(speed) for _, speed in speeds)
        scale = min(1.0, self.max_rps / peak) if peak else 1.0
        goal = tuple(scale * value for value in self.target)
        delta = tuple(target - previous for target, previous in zip(goal, self.applied))
        peak_delta = max(abs(speed) for _, speed in self.kinematics.cmd_vel_to_motor_rps(*delta))
        dt = CONTROL_PERIOD_S if last_tick is None else min(CONTROL_PERIOD_S, max(0.0, now - last_tick))
        fraction = min(1.0, self.accel_rps_s * dt / peak_delta) if peak_delta else 1.0
        applied = tuple(value + fraction * step for value, step in zip(self.applied, delta))
        if applied == self.applied:
            return
        try:
            self.board.set_motor_speed(self.kinematics.cmd_vel_to_motor_rps(*applied))
        except (OSError, ValueError) as exc:
            self.fault(f'fallo serie: {exc}', ros_ns)
        else:
            self.applied = applied
