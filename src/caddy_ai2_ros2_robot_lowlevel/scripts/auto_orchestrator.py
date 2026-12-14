#!/usr/bin/env python3
"""Orquestador del modo AUTO del Caddy AI2.

Sigue el estado del PLC y levanta o tumba el control del coche:

- PLC en AUTO (PRE 130 / MARCHA 230 / POST 330): activa el hardware de la
  dirección (configure + activate: el drive pasa a OPERATION_ENABLED), activa
  bicycle_steering_controller y, cuando todo está arriba, pide el control al PLC
  (control_request=1) para que pase de AUTO_PRE a AUTO_MARCHA.
- Cualquier otro estado (OFF, MANUAL, ALARMA, ERROR) o PLC sin datos durante
  `plc_timeout_s`: control_request=0, desactiva el controlador y deja la
  dirección en `unconfigured` (drive en QUICK_STOP, CAN cerrado), así que en
  MANUAL o con la llave quitada la dirección no tiene par.

Arranque en reposo: el control (y por tanto el Interlock) solo se pide en
AUTO_PRE cuando la referencia de velocidad lleva `rearm_quiet_s` a cero (o sin
mensajes), tanto la primera vez como al volver de MARCHA. Si el Curtis recibe el
Interlock con consigna de acelerador distinta de 0 salta el fallo de secuencia
(HPD, código 47 visto el 2026-12-14). Una vez en MARCHA se mantiene.

La tracción se queda activa siempre: sin Interlock del PLC el Curtis no se mueve.
Publica además la velocidad real (mm/s, de /joint_states) en el registro
velocity del PLC, que la usa para confirmar velocidad cero en PRE y POST.

Parámetros (ros2 param set /auto_orchestrator ...):
  request_control (bool, true): false = no pedir el control aunque todo esté listo.
"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node

from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState

ST2_AUTO_PRE, ST2_AUTO_MARCHA, ST2_AUTO_POST, ST2_AUTO_ALARMA = 130, 230, 330, 430
AUTO_UP_STATES = (ST2_AUTO_PRE, ST2_AUTO_MARCHA, ST2_AUTO_POST)

DOWN, BRINGING_UP, UP, TEARING_DOWN = "DOWN", "BRINGING_UP", "UP", "TEARING_DOWN"


class AutoOrchestrator(Node):

    def __init__(self):
        super().__init__("auto_orchestrator")
        p = self.declare_parameter
        self.cm = p("controller_manager", "/controller_manager").value
        self.plc_ns = p("plc_gpio_controller", "/plc/plc_schneider_gpio_controller").value
        self.steering_hw = p("steering_hardware", "steering_system").value
        self.motion_controller = p("motion_controller", "bicycle_steering_controller").value
        self.jsb = p("joint_state_broadcaster", "joint_state_broadcaster").value
        self.traction_joint = p("traction_joint", "traction_joint").value
        self.wheel_radius = p("wheel_radius", 0.235).value
        self.plc_timeout_s = p("plc_timeout_s", 1.0).value
        self.retry_s = p("retry_s", 5.0).value
        self.rearm_quiet_s = p("rearm_quiet_s", 1.0).value
        p("request_control", True)

        self.set_hw = self.create_client(
            SetHardwareComponentState, f"{self.cm}/set_hardware_component_state")
        self.switch = self.create_client(SwitchController, f"{self.cm}/switch_controller")

        self.cmd_pub = self.create_publisher(
            DynamicInterfaceGroupValues, f"{self.plc_ns}/commands", 10)
        self.create_subscription(
            DynamicInterfaceGroupValues, f"{self.plc_ns}/gpio_states", self._on_plc, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(
            TwistStamped, f"/{self.motion_controller}/reference", self._on_ref, 10)
        self.last_moving_ref = None   # última referencia con velocidad != 0
        self.need_rearm = False       # tras salir de MARCHA, esperar referencia a 0
        self.prev_plc_state = None

        self.plc_state = None
        self.plc_stamp = None
        self.velocity_mm_s = 0.0
        self.vel_stamp = None
        self.state = DOWN
        self.steps = []
        self.busy = False
        self.next_try = self.get_clock().now()

        self.create_timer(0.1, self._tick)  # 10 Hz: decisión + control_request al PLC
        self.get_logger().info("Orquestador AUTO listo: espera a que el PLC esté en AUTO")

    # ── Entradas ───────────────────────────────────────────────────────────
    def _on_plc(self, msg):
        for group, values in zip(msg.interface_groups, msg.interface_values):
            if group != "plc_io":
                continue
            d = dict(zip(values.interface_names, values.values))
            if "plc_state" in d:
                self.plc_state = int(d["plc_state"])
                self.plc_stamp = self.get_clock().now()

    def _on_joints(self, msg):
        if self.traction_joint in msg.name:
            i = msg.name.index(self.traction_joint)
            if i < len(msg.velocity) and math.isfinite(msg.velocity[i]):
                self.velocity_mm_s = msg.velocity[i] * self.wheel_radius * 1000.0
                self.vel_stamp = self.get_clock().now()

    def _on_ref(self, msg):
        if abs(msg.twist.linear.x) > 1e-3:
            self.last_moving_ref = self.get_clock().now()

    def _ref_quiet(self, now):
        return (self.last_moving_ref is None or
                (now - self.last_moving_ref).nanoseconds * 1e-9 >= self.rearm_quiet_s)

    def _plc_ok(self, now):
        return (self.plc_stamp is not None and
                (now - self.plc_stamp).nanoseconds * 1e-9 < self.plc_timeout_s)

    # ── Bucle ──────────────────────────────────────────────────────────────
    def _tick(self):
        now = self.get_clock().now()
        want_up = self._plc_ok(now) and self.plc_state in AUTO_UP_STATES

        if not self.busy:
            if want_up and self.state == DOWN and now >= self.next_try:
                self._start(BRINGING_UP, self._bring_up_steps())
            elif not want_up and self.state in (UP, BRINGING_UP):
                self._start(TEARING_DOWN, self._tear_down_steps())
        elif not want_up and self.state == BRINGING_UP:
            # Se ha salido de AUTO a mitad de la activación: al acabar el paso
            # en curso se tumba todo.
            self.steps = []

        # Rearme tras salir de AUTO_MARCHA
        if self.prev_plc_state == ST2_AUTO_MARCHA and self.plc_state != ST2_AUTO_MARCHA:
            self.need_rearm = True
            self.get_logger().warn(
                f"PLC ha salido de AUTO_MARCHA ({self.plc_state}): no se pide el control "
                f"hasta que la referencia lleve {self.rearm_quiet_s:.1f} s a 0")
        self.prev_plc_state = self.plc_state
        if self.need_rearm and self.plc_state != ST2_AUTO_MARCHA and self._ref_quiet(now):
            self.need_rearm = False
            self.get_logger().info("Referencia a 0: se puede volver a pedir el control")
        if not want_up:
            self.need_rearm = False

        # En PRE solo se pide el control con la referencia en reposo
        quiet_ok = self.plc_state == ST2_AUTO_MARCHA or self._ref_quiet(now)
        if (self.state == UP and want_up and not quiet_ok and
                self.plc_state == ST2_AUTO_PRE):
            self.get_logger().warn(
                "Referencia de velocidad distinta de 0: no se pide el control hasta que "
                f"lleve {self.rearm_quiet_s:.1f} s a 0", throttle_duration_sec=2.0)
        request = (self.state == UP and want_up and not self.need_rearm and quiet_ok and
                   self.get_parameter("request_control").value)
        self._publish_plc_command(1.0 if request else 0.0)

    def _publish_plc_command(self, control_request):
        vel = 0.0
        if self.vel_stamp is not None and \
                (self.get_clock().now() - self.vel_stamp).nanoseconds < 500_000_000:
            vel = max(-32000.0, min(32000.0, round(self.velocity_mm_s)))
        msg = DynamicInterfaceGroupValues()
        msg.interface_groups = ["plc_io"]
        iv = InterfaceValue()
        iv.interface_names = ["control_request", "velocity"]
        iv.values = [control_request, float(vel)]
        msg.interface_values = [iv]
        self.cmd_pub.publish(msg)

    # ── Secuencias ─────────────────────────────────────────────────────────
    def _bring_up_steps(self):
        # (nombre, llamada, tolerante): un paso tolerante no aborta si falla
        return [
            ("dirección → active",
             lambda: self._hw(State.PRIMARY_STATE_ACTIVE, "active"), False),
            (f"activar {self.motion_controller}",
             lambda: self._sw([self.motion_controller], []), False),
            # Reinicia el broadcaster para que publique también steering_joint
            (f"reiniciar {self.jsb}",
             lambda: self._sw([], [self.jsb], best_effort=True), True),
            (f"activar {self.jsb}", lambda: self._sw([self.jsb], [], best_effort=True), True),
        ]

    def _tear_down_steps(self):
        return [
            (f"desactivar {self.motion_controller} y {self.jsb}",
             lambda: self._sw([], [self.motion_controller, self.jsb], best_effort=True), True),
            ("dirección → unconfigured",
             lambda: self._hw(State.PRIMARY_STATE_UNCONFIGURED, "unconfigured"), False),
            (f"activar {self.jsb} (solo tracción)",
             lambda: self._sw([self.jsb], [], best_effort=True), True),
        ]

    def _start(self, state, steps):
        self.get_logger().info(f"{state} (PLC en {self.plc_state})")
        self.state = state
        self.steps = steps
        self._next_step()

    def _next_step(self):
        if not self.steps:
            self.busy = False
            if self.state == BRINGING_UP:
                self.state = UP
                self.get_logger().info("AUTO listo: dirección y bicycle_steering_controller "
                                       "activos, se pide el control al PLC")
            elif self.state == TEARING_DOWN:
                self.state = DOWN
                self.get_logger().info("Control tumbado: dirección sin par")
            return
        name, call, tolerant = self.steps.pop(0)
        self.busy = True
        future = call()
        if future is None:
            self._step_result(name, False, tolerant, "servicio no disponible")
            return
        future.add_done_callback(lambda f, n=name, t=tolerant: self._step_done(n, t, f))

    def _step_done(self, name, tolerant, future):
        try:
            ok = bool(getattr(future.result(), "ok", False))
            why = "" if ok else "respuesta ok=false"
        except Exception as e:  # noqa: BLE001
            ok, why = False, str(e)
        self._step_result(name, ok, tolerant, why)

    def _step_result(self, name, ok, tolerant, why):
        if ok:
            self.get_logger().info(f"  ✓ {name}")
        elif tolerant:
            self.get_logger().warn(f"  ~ {name}: {why} (se sigue)")
        else:
            self.get_logger().error(f"  ✗ {name}: {why}")
            self.busy = False
            self.next_try = self.get_clock().now() + Duration(
                seconds=self.retry_s)
            if self.state == BRINGING_UP:
                # Fallo al levantar: tumbarlo todo y reintentar tras retry_s
                self._start(TEARING_DOWN, self._tear_down_steps())
            else:
                # Fallo al tumbar: se da por abajo y se reintenta el ciclo más tarde
                self.state = DOWN
            return
        self._next_step()
        if self.state == UP and not self._still_want_up():
            self._start(TEARING_DOWN, self._tear_down_steps())

    def _still_want_up(self):
        return self._plc_ok(self.get_clock().now()) and self.plc_state in AUTO_UP_STATES

    # ── Servicios ──────────────────────────────────────────────────────────
    def _hw(self, state_id, label):
        if not self.set_hw.wait_for_service(timeout_sec=0.5):
            return None
        req = SetHardwareComponentState.Request()
        req.name = self.steering_hw
        req.target_state = State(id=state_id, label=label)
        return self.set_hw.call_async(req)

    def _sw(self, activate, deactivate, best_effort=False):
        if not self.switch.wait_for_service(timeout_sec=0.5):
            return None
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = (SwitchController.Request.BEST_EFFORT if best_effort
                          else SwitchController.Request.STRICT)
        req.activate_asap = True
        req.timeout = Duration(seconds=10.0).to_msg()
        return self.switch.call_async(req)


def main():
    rclpy.init()
    node = AutoOrchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Al salir: soltar el control (el PLC además lo detecta por heartbeat)
        try:
            node._publish_plc_command(0.0)
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
