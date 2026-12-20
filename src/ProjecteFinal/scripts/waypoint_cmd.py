#!/usr/bin/env python3
# Martí Sayago Torres
"""Envía comandos al waypoint_follower. Se añaden a la cola y se ejecutan después de la ruta.

    ros2 run projecte_final waypoint_cmd.py go 8        # punto 8 de la ruta
    ros2 run projecte_final waypoint_cmd.py go 4.5 -2   # posición (x, y) del mapa
    ros2 run projecte_final waypoint_cmd.py             # modo interactivo, 'q' para salir
"""
import math
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

COMMAND_TOPIC = "waypoint_commands"
NUM_WAYPOINTS = 10   # len(WAYPOINTS) de waypoint_follower.py
USAGE = f"Uso: go <posición 1-{NUM_WAYPOINTS}>  |  go <x> <y>"


def is_valid(text: str) -> bool:
    """Solo comprueba el formato; si el punto está libre en el mapa lo comprueba el follower."""
    parts = text.split()
    try:
        match parts:
            case ["go", n]:
                return 1 <= int(n) <= NUM_WAYPOINTS
            case ["go", x, y]:
                return math.isfinite(float(x)) and math.isfinite(float(y))
    except ValueError:
        pass
    return False


def wait_for_follower(node, publisher, timeout: float = 5.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if publisher.get_subscription_count():
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return False


def send(publisher, text: str) -> None:
    text = " ".join(text.split())
    if not is_valid(text):
        print(f"No se entiende '{text}'. {USAGE}")
        return
    if not publisher.get_subscription_count():
        print("waypoint_follower no se está ejecutando: comando no enviado.")
        return
    publisher.publish(String(data=text))
    if publisher.wait_for_all_acked(Duration(seconds=2)):
        print(f"Enviado '{text}'. Se ejecutará después de la ruta y de los comandos anteriores (ver el log de waypoint_follower).")
    else:
        print(f"waypoint_follower no ha confirmado '{text}'.")


def main():
    args = remove_ros_args(sys.argv)[1:]
    rclpy.init()
    node = rclpy.create_node("waypoint_cmd")
    # Volatile, igual que el follower: un comando no se reenvía a un follower nuevo.
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    publisher = node.create_publisher(String, COMMAND_TOPIC, qos)
    try:
        if not wait_for_follower(node, publisher):
            print("waypoint_follower no se está ejecutando (nadie escucha en /waypoint_commands).")
        elif args:
            send(publisher, " ".join(args))
        else:
            print(USAGE + "   (q para salir)")
            while rclpy.ok():
                line = input("> ").strip()
                if line in ("q", "quit", "exit"):
                    break
                if line:
                    send(publisher, line)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
