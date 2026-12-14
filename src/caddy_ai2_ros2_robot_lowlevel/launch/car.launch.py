"""Coche real (LattePanda): PLC + dirección + tracción + bicycle_steering_controller.

Sustituye a robot.launch.py (roto: plantilla SDF antigua y tracción como controller).

  ros2 launch caddy_ai2_ros2_robot_lowlevel car.launch.py

- /controller_manager (50 Hz): hardware de dirección (AMC, can_steer_drv) y de
  tracción (Curtis, can_trac_drv). La tracción arranca activa (reset del Curtis, ~5 s);
  sin Interlock del PLC el Curtis no se mueve.
- /plc/controller_manager: PLC TM241 por Modbus TCP.
- auto_orchestrator: la dirección arranca SIN configurar (drive sin par) y
  bicycle_steering_controller inactivo. Cuando el PLC entra en AUTO (130/230/330) el
  orquestador activa la dirección y el controlador y pide el control al PLC
  (control_request=1); al salir de AUTO (llave, MANUAL, ALARMA, PLC sin datos) lo
  tumba todo. No hace falta publicar control_request a mano.
- use_plc:=false (banco, sin PLC ni orquestador): dirección y controlador activos
  desde el arranque.

Referencia (geometry_msgs/TwistStamped, hay que refrescarla; sin mensajes en 0,5 s
la tracción va a 0):
  ros2 topic pub -r 10 /bicycle_steering_controller/reference geometry_msgs/msg/TwistStamped \
      "{twist: {linear: {x: 0.3}, angular: {z: 0.1}}}"
No pedir el control aunque el PLC esté en AUTO:
  ros2 param set /auto_orchestrator request_control false
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_PKG = "caddy_ai2_ros2_robot_lowlevel"
_PLC_PKG = "caddy_ai2_ros2_plc_schneider_tm241ce40t"


def _xacro(path, **args):
    cmd = ["xacro", path] + [f"{k}:={v}" for k, v in args.items()]
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout


def _launch(context, *args, **kwargs):
    cfg = context.launch_configurations
    share = get_package_share_directory(_PKG)
    controllers = os.path.join(share, "config", "car_controllers.yaml")

    car_description = {"robot_description": ParameterValue(
        _xacro(os.path.join(share, "description", "caddy_ai2_lowlevel.urdf.xacro"),
               update_rate=50, max_velocity_mps=cfg["max_velocity_mps"]),
        value_type=str)}

    use_plc = cfg["use_plc"].lower() in ("true", "1")
    cm_params = [controllers]
    if use_plc:
        # La dirección arranca sin configurar: sin par hasta que el orquestador la active
        cm_params.append({"hardware_components_initial_state.unconfigured": ["steering_system"]})

    actions = [
        # En Jazzy el controller_manager lee la descripción del topic robot_description
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[car_description], output="both"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=cm_params, output="both"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"],
             output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["bicycle_steering_controller", "--controller-manager-timeout", "60"]
             + (["--inactive"] if use_plc else []),
             output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["forward_position_command_controller",
                        "forward_velocity_command_controller", "--inactive",
                        "--controller-manager-timeout", "60"],
             output="screen"),
    ]

    if use_plc:
        plc_share = get_package_share_directory(_PLC_PKG)
        plc_description = {"robot_description": ParameterValue(
            _xacro(os.path.join(plc_share, "urdf", "plc_schneider.urdf.xacro"),
                   ip_address=cfg["plc_ip"], port=502),
            value_type=str)}
        plc_config = os.path.join(share, "config", "plc.yaml")
        actions += [
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 namespace="plc", parameters=[plc_description], output="both"),
            Node(package="controller_manager", executable="ros2_control_node",
                 namespace="plc", parameters=[plc_config], output="both"),
            Node(package="controller_manager", executable="spawner", namespace="plc",
                 arguments=["plc_schneider_gpio_controller", "--param-file", plc_config,
                            "-c", "/plc/controller_manager"],
                 output="screen"),
            Node(package=_PKG, executable="auto_orchestrator.py", name="auto_orchestrator",
                 parameters=[{"wheel_radius": 0.235}], output="screen"),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_plc", default_value="true",
                              description="Lanzar también el PLC (namespace /plc)"),
        DeclareLaunchArgument("plc_ip", default_value="10.10.10.2"),
        DeclareLaunchArgument("max_velocity_mps", default_value="1.0",
                              description="Límite de velocidad de la tracción (m/s)"),
        OpaqueFunction(function=_launch),
    ])
