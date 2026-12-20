#!/usr/bin/env python3
# Martí Sayago Torres

import math
from collections import deque
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.srv import ClearCostmapAroundRobot
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

# Cada punto está a 1 m de una pared, de cara a su ArUco (yaw en grados, frame map). "go N" va al punto N.
WAYPOINTS = [
    {"x": 4.9, "y": -5.0, "yaw": 0, "aruco": 1},
    {"x": 7.5, "y": 10.5, "yaw": 0, "aruco": 2},
    {"x": 12.0, "y": 11.9, "yaw": 90, "aruco": 3},
    {"x": 3.0, "y": 11.9, "yaw": 90, "aruco": 4},
    {"x": -16.9, "y": 9.5, "yaw": 180, "aruco": 5},
    {"x": -8.0, "y": 2.9, "yaw": 90, "aruco": 6},
    {"x": -15.1, "y": -0.25, "yaw": 0, "aruco": 7},
    {"x": -13.472, "y": -10.028, "yaw": 135, "aruco": 8},
    {"x": -2.5, "y": -11.9, "yaw": -90, "aruco": 9},
    {"x": -4.9, "y": 6.0, "yaw": 180, "aruco": 10},
]

OBSTACLE_LAYER = "obstacle_layer"
SENSOR_AREA = 6.0      # 2 x obstacle_max_range del costmap global
# Cuadrado de 80 m para vaciar todo el mapa
WHOLE_MAP = 80.0
RESCAN_TIME = 2.0
BLOCKED_CHECK_PERIOD = 5.0
RECHECK_PERIOD = 60.0
MAX_RECHECKS = 3
MAX_RETRIES = 3
# Tiempo máximo (de simulación) para llegar a un punto, contando las esperas con el camino bloqueado.
# Después se pasa al siguiente, para que un punto inalcanzable no pare la cola.
GIVE_UP_TIME = 600.0
ALIGN_TOLERANCE = math.radians(3.0)
MAX_ALIGN_TURNS = 3
COMMAND_TOPIC = "waypoint_commands"


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y**2 + q.z**2))


def angle_difference(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def make_goal(x: float, y: float, yaw: float) -> PoseStamped:
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation.z = math.sin(yaw / 2.0)
    goal.pose.orientation.w = math.cos(yaw / 2.0)
    return goal


class RouteRunner:
    def __init__(self, nav: BasicNavigator):
        self.nav = nav
        self.log = nav.get_logger()
        self.amcl_pose = None
        self.map = None
        self.commands = deque()
        self.clear_client = nav.create_client(ClearCostmapAroundRobot, "global_costmap/clear_around_global_costmap")
        self.aruco_client = nav.create_client(Trigger, "aruco_localizer/correct")

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        nav.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl_pose, latched)
        nav.create_subscription(OccupancyGrid, "map", self.on_map, latched)
        # Volatile: un follower reiniciado no vuelve a ejecutar comandos viejos.
        commands_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.VOLATILE)
        nav.create_subscription(String, COMMAND_TOPIC, self.on_command, commands_qos)

        # /amcl_pose no se actualiza al girar poco: el yaw actual se lee de la TF.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, nav)

    def on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self.amcl_pose = msg.pose.pose

    def on_map(self, msg: OccupancyGrid) -> None:
        self.map = msg

    # ---------- Comandos ----------

    def on_command(self, msg: String) -> None:
        text = " ".join(msg.data.split())
        target = self.parse_command(text)
        if target is None:
            return
        self.commands.append((text, target))
        self.log.info(f"Comando '{text}' en cola (posición {len(self.commands)} después de la ruta).")

    def parse_command(self, text: str):
        """'go N' -> el punto N; 'go X Y' -> la posición (X, Y); None si el comando no es válido."""
        try:
            match text.split():
                case ["go", n]:
                    n = int(n)
                    if 1 <= n <= len(WAYPOINTS):
                        return WAYPOINTS[n - 1]
                    self.log.error(f"Comando '{text}' rechazado: las posiciones van de 1 a {len(WAYPOINTS)}.")
                    return None
                case ["go", x, y]:
                    x, y = float(x), float(y)
                    if not (math.isfinite(x) and math.isfinite(y)):
                        raise ValueError
                    if not self.is_free(x, y):
                        self.log.error(f"Comando '{text}' rechazado: ({x}, {y}) está fuera del mapa o dentro de un obstáculo.")
                        return None
                    return (x, y)
        except ValueError:
            pass
        self.log.error(f"No se entiende el comando '{text}'. Usa 'go <posición>' o 'go <x> <y>'.")
        return None

    def is_free(self, x: float, y: float) -> bool:
        if self.map is None:
            return True
        info = self.map.info
        col = int((x - info.origin.position.x) / info.resolution)
        row = int((y - info.origin.position.y) / info.resolution)
        inside = 0 <= col < info.width and 0 <= row < info.height
        return inside and 0 <= self.map.data[row * info.width + col] < 50

    # ---------- Esperas ----------

    def now(self) -> float:
        return self.nav.get_clock().now().nanoseconds / 1e9

    def wait(self, seconds: float) -> None:
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self.nav, timeout_sec=0.1)

    def wait_until_task_done(self) -> None:
        while not self.nav.isTaskComplete():
            self.wait(0.1)

    # ---------- Costmap y caminos ----------

    def clear_costmap(self, size: float) -> None:
        if not self.clear_client.wait_for_service(timeout_sec=5.0):
            self.log.warning(f"Servicio {self.clear_client.srv_name} no disponible.")
            return
        request = ClearCostmapAroundRobot.Request(reset_distance=size, plugins=[OBSTACLE_LAYER])
        future = self.clear_client.call_async(request)
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=5.0)
        if not future.done() or not future.result().success:
            self.log.warning("No se ha podido vaciar el costmap: pueden quedar obstáculos viejos en memoria.")
        self.wait(RESCAN_TIME)

    def has_path(self, goal: PoseStamped) -> bool:
        goal.header.stamp = self.nav.get_clock().now().to_msg()
        return self.nav.getPath(goal, goal, use_start=False) is not None

    def report_blocked(self) -> None:
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        if self.amcl_pose is None:
            where = "desconocida (todavía no se ha recibido /amcl_pose)"
        else:
            p = self.amcl_pose.position
            yaw = math.degrees(yaw_from_quaternion(self.amcl_pose.orientation))
            where = f"x={p.x:.2f} m, y={p.y:.2f} m, yaw={yaw:.0f}° (frame map)"
        self.log.error(
            "\n"
            "=============== ALERTA: TODOS LOS CAMINOS BLOQUEADOS ===============\n"
            f"  Hora:              {now}\n"
            "  Todos los caminos hacia el siguiente punto están bloqueados.\n"
            "  Por favor, retira los obstáculos.\n"
            f"  Posición robot:    {where}\n"
            "  El robot espera y continuará cuando haya un camino libre.\n"
            f"  Si no aparece ningún camino en {GIVE_UP_TIME:.0f} s de intentos, se salta este punto.\n"
            "===================================================================="
        )

    def wait_for_path(self, label: str, goal: PoseStamped, allow_recheck: bool, deadline: float) -> bool:
        """Espera a que se desbloquee el camino.

        Devuelve True si el camino aparece al olvidar los obstáculos que ya no se ven (el robot tiene que ir
        a comprobarlos) y False si aparece un camino a la vista o se llega a deadline.
        """
        self.clear_costmap(SENSOR_AREA)
        if self.has_path(goal):
            return False
        self.report_blocked()
        blocked_since = self.now()
        while rclpy.ok() and self.now() < deadline:
            self.clear_costmap(SENSOR_AREA)
            if self.has_path(goal):
                self.log.info(f"El camino hacia {label} está libre. Se reanuda la ruta.")
                return False
            if allow_recheck and self.now() - blocked_since >= RECHECK_PERIOD:
                self.log.warning(f"Bloqueado durante {RECHECK_PERIOD:.0f} s: se olvidan los obstáculos fuera de la vista para volver a comprobarlos.")
                self.clear_costmap(WHOLE_MAP)
                if self.has_path(goal):
                    self.log.info("Un sitio que estaba bloqueado puede estar libre ahora. Se va a comprobarlo.")
                    return True
                self.report_blocked()
                blocked_since = self.now()
            self.wait(BLOCKED_CHECK_PERIOD - RESCAN_TIME)   # clear_costmap ya ha esperado RESCAN_TIME
        return False

    # ---------- Navegación ----------

    def navigate(self, label: str, goal: PoseStamped) -> bool:
        retries = rechecks = 0
        deadline = self.now() + GIVE_UP_TIME
        while rclpy.ok():
            if self.now() >= deadline:
                self.log.error(f"{label} no alcanzado en {GIVE_UP_TIME:.0f} s: se abandona.")
                return False
            self.log.info(f"Navegando hacia {label}.")
            goal.header.stamp = self.nav.get_clock().now().to_msg()
            if not self.nav.goToPose(goal):
                self.log.error("Nav2 ha rechazado el objetivo.")
                return False
            self.wait_until_task_done()

            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                return True
            if result == TaskResult.CANCELED:
                self.log.warning("Navegación cancelada.")
                return False

            if self.has_path(goal):
                if retries < MAX_RETRIES:
                    retries += 1
                    self.log.warning(f"{label} no alcanzado pero existe un camino: reintento {retries}/{MAX_RETRIES}.")
                else:
                    self.log.error(f"{label}: existe un camino pero Nav2 no puede seguirlo. Se reintenta en {RECHECK_PERIOD:.0f} s.")
                    self.wait(RECHECK_PERIOD)
                    retries = 0
                continue

            allow_recheck = rechecks < MAX_RECHECKS
            if not allow_recheck:
                self.log.warning(f"{MAX_RECHECKS} comprobaciones sin éxito: se espera parado hasta que haya un camino libre a la vista o se abandone el punto.")
            if self.wait_for_path(label, goal, allow_recheck, deadline):
                rechecks += 1
                self.log.info(f"Comprobación {rechecks}/{MAX_RECHECKS} hacia {label}.")
            retries = 0
        return False

    def current_yaw(self):
        try:
            q = self.tf_buffer.lookup_transform("map", "base_footprint", Time()).transform.rotation
        except TransformException as e:
            self.log.warning(f"No hay transformada map -> base_footprint: {e}")
            return None
        return yaw_from_quaternion(q)

    def face(self, target_yaw: float, aruco: int) -> None:
        for turn in range(MAX_ALIGN_TURNS + 1):
            yaw = self.current_yaw()
            if yaw is None:
                return
            error = angle_difference(target_yaw, yaw)
            if abs(error) <= ALIGN_TOLERANCE:
                self.log.info(f"De cara al ArUco ID {aruco} (error de yaw {math.degrees(error):.1f}°).")
                return
            if turn == MAX_ALIGN_TURNS:
                break
            self.log.info(f"Alineando con el ArUco ID {aruco}: girando {math.degrees(error):.1f}°.")
            if not self.nav.spin(spin_dist=error, time_allowance=10):
                return
            self.wait_until_task_done()
            self.wait(0.3)
        self.log.warning(f"No se ha podido alinear con el ArUco ID {aruco} con menos de {math.degrees(ALIGN_TOLERANCE):.0f}°.")

    def correct_with_aruco(self) -> bool:
        if not self.aruco_client.wait_for_service(timeout_sec=2.0):
            self.log.warning(f"Servicio {self.aruco_client.srv_name} no disponible: posición no corregida.")
            return False
        self.wait(1.0)   # el localizer hace la media de las imágenes del último segundo con el robot parado
        future = self.aruco_client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.nav, future, timeout_sec=5.0)
        if not future.done():
            self.log.warning("Tiempo agotado en la corrección con ArUco.")
            return False
        response = future.result()
        if response.success:
            self.log.info(response.message)
            self.wait(0.5)
        else:
            self.log.warning(response.message)
        return response.success

    def visit_waypoint(self, waypoint: dict, label: str) -> bool:
        yaw = math.radians(waypoint["yaw"])
        if not self.navigate(label, make_goal(waypoint["x"], waypoint["y"], yaw)):
            return False
        self.face(yaw, waypoint["aruco"])
        if self.correct_with_aruco():
            self.face(yaw, waypoint["aruco"])
        return True

    def visit_position(self, x: float, y: float, label: str) -> bool:
        # Llega mirando en la dirección en la que ha venido.
        yaw = 0.0
        if self.amcl_pose is not None:
            p = self.amcl_pose.position
            yaw = math.atan2(y - p.y, x - p.x)
        return self.navigate(label, make_goal(x, y, yaw))

    # ---------- Ruta y cola de comandos ----------

    def run_route(self) -> None:
        total = len(WAYPOINTS)
        skipped = 0
        self.clear_costmap(WHOLE_MAP)
        for i, waypoint in enumerate(WAYPOINTS, 1):
            if self.visit_waypoint(waypoint, f"punto de ruta {i}/{total}"):
                self.log.info(f"Punto de ruta {i}/{total} alcanzado. Se olvidan los obstáculos que ya no se ven.")
            else:
                skipped += 1
                self.log.error(f"Punto de ruta {i}/{total} saltado.")
            self.clear_costmap(WHOLE_MAP)
        if skipped:
            self.log.info(f"Ruta completada ({skipped} de {total} puntos saltados).")
        else:
            self.log.info("Ruta completada.")

    def serve_commands(self) -> None:
        self.log.info(f"Esperando comandos: ros2 run projecte_final waypoint_cmd.py go <1-{len(WAYPOINTS)}> | go <x> <y>")
        while rclpy.ok():
            if not self.commands:
                self.wait(0.2)
                continue
            text, target = self.commands.popleft()
            label = f"comando '{text}'"
            if isinstance(target, dict):
                done = self.visit_waypoint(target, label)
            else:
                done = self.visit_position(*target, label)
            self.log.info(f"{label} {'completado' if done else 'no completado'}. Comandos pendientes: {len(self.commands)}.")
            self.clear_costmap(WHOLE_MAP)


def main():
    # Ctrl+C como KeyboardInterrupt para poder cancelar la navegación
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nav = BasicNavigator(node_name="waypoint_navigation")
    nav.set_parameters([Parameter("use_sim_time", value=True)])
    try:
        # La pose inicial la pone nav2_params.yaml, por eso no se espera a AMCL.
        nav.waitUntilNav2Active(localizer="bt_navigator")
        runner = RouteRunner(nav)
        runner.run_route()
        runner.serve_commands()
    except KeyboardInterrupt:
        if nav.goal_handle:
            future = nav.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(nav, future, timeout_sec=2.0)
    finally:
        nav.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
