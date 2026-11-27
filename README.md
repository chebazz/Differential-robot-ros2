# Robot móvil diferencial con ROS 2 Jazzy

Robot móvil de tracción diferencial **construido en físico** y simulado en
**Gazebo Harmonic**. Mapea el entorno con un **Kinect 360** (cámara RGB-D),
navega de forma autónoma con **Nav2** y se puede teleoperar con un mando PS4.

El mismo paquete (`my_bot`) sirve para la simulación y para el robot real. Solo
cambia el archivo de arranque.

## Hardware

| Componente | Detalle |
|---|---|
| Computadora a bordo | Raspberry Pi 5 con ROS 2 Jazzy |
| Microcontrolador | Arduino Nano (control de motores y lectura de encoders) |
| Driver de motores | L298N |
| Motores | 2 × JGA25-370 con encoder de cuadratura |
| Sensor | Kinect 360 (RGB-D), convertido a `LaserScan` para SLAM 2D |
| Teleoperación | Mando PS4 |
| Geometría | Ruedas de Ø 100 mm, separación entre ruedas de 0,35 m, rueda loca |

## Arquitectura

```
                         ┌──── /cmd_vel_joy ◄── teleop_twist_joy ◄── mando PS4
 twist_mux (prioridad) ◄─┤
        │                └──── /cmd_vel_nav ◄── Nav2
        ▼
     /cmd_vel ──► arduino_driver.py ──serial──► Arduino Nano ──► L298N ──► motores
                        ▲                            │
                        └──── ticks de encoders ─────┘
                        │
                        └──► /odom + TF odom→base_link

 Kinect 360 ──► depthimage_to_laserscan ──► /scan ──► RTAB-Map / slam_toolbox ──► /map
            └─► pcl_ros (voxel grid) ──► nube de puntos filtrada (RViz)
```

- **Prioridad de mando:** `twist_mux` da prioridad al joystick (100) sobre Nav2
  (10). El operador puede tomar el control en cualquier momento.
- **Firmware** (`firmware/motor_controller.ino`): control de velocidad por rueda
  con *feedforward* + PI. Recibe la velocidad objetivo en ticks/s y devuelve los
  ticks acumulados de los encoders cada 50 ms.
- **Driver ROS 2** (`scripts/arduino_driver.py`): convierte `/cmd_vel` en
  velocidades de rueda, calcula la odometría a partir de los encoders y publica
  `/odom` y la TF `odom → base_link`.

## Estructura del paquete

```
my_bot/
├── description/   # URDF/Xacro: chasis, ruedas, Kinect, plugins de Gazebo
├── launch/        # Arranque para simulación, robot real, SLAM, Nav2, joystick y RViz
├── config/        # Parámetros de Nav2, slam_toolbox, twist_mux, joystick y RViz
├── worlds/        # Mundos de Gazebo (vacío y con obstáculos)
├── scripts/       # Driver del Arduino, navegación por waypoints, utilidades del Kinect
└── firmware/      # Firmware del Arduino Nano
```

### Archivos de arranque

| Archivo | Para qué sirve |
|---|---|
| `launch_sim.launch.py` | Gazebo + robot + puente ROS-GZ + Kinect simulado + `twist_mux` |
| `launch_real.launch.py` | Robot físico: driver del Arduino, Kinect, joystick, `twist_mux`, RTAB-Map y Nav2 |
| `rtabmap.launch.py` | SLAM 2D con RTAB-Map a partir de `/scan` |
| `slam.launch.py` / `online_async_launch.py` | SLAM 2D con `slam_toolbox` |
| `navigation.launch.py` | Nav2 (planificador NavFn + controlador DWB) |
| `joystick.launch.py` | Mando PS4 → `/cmd_vel_joy` |
| `kinect_only.launch.py` | Driver del Kinect real, filtro de la nube de puntos y conversión a `/scan` |
| `rviz_pc.launch.py` | RViz en una PC externa conectada por Wi-Fi |
| `rsp.launch.py` | `robot_state_publisher` con el URDF |

## Instalación

Requisitos: Ubuntu 24.04, ROS 2 Jazzy y Gazebo Harmonic.

```bash
mkdir -p ~/diferential_robot_ws/src
cd ~/diferential_robot_ws/src
git clone https://github.com/chebazz/Differential-robot-ros2.git my_bot

cd ~/diferential_robot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Para el robot real también hace falta el paquete `kinect_ros2` (driver del
Kinect 360) en el mismo workspace.

## Uso

### Simulación (Gazebo)

```bash
# Robot en el mundo con obstáculos (por defecto) o en uno vacío
ros2 launch my_bot launch_sim.launch.py
ros2 launch my_bot launch_sim.launch.py world:=empty.world

# SLAM 2D (otra terminal)
ros2 launch my_bot slam.launch.py use_sim_time:=true

# Navegación autónoma (otra terminal)
ros2 launch my_bot navigation.launch.py use_sim_time:=true

# Teleoperación con mando PS4
ros2 launch my_bot joystick.launch.py
```

### Robot físico

```bash
# En la Raspberry Pi: lanza todo (driver, Kinect, joystick, SLAM y Nav2)
ros2 launch my_bot launch_real.launch.py serial_port:=/dev/ttyUSB0
```

Para ver el robot desde otra PC en la misma red:

```bash
export ROS_DOMAIN_ID=42
export ROS_STATIC_PEERS=<IP de la Raspberry>
ros2 launch my_bot rviz_pc.launch.py
```

### Navegación por waypoints

```bash
# Waypoints fijos, definidos en la lista WAYPOINTS del script
ros2 run my_bot waypoint_nav.py

# Waypoints marcados con clics en RViz (topic /waypoint_pose); ENTER para empezar
ros2 run my_bot waypoint_interactive.py
```

## Topics principales

| Topic | Tipo | Descripción |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Velocidad final que recibe el robot (salida de `twist_mux`) |
| `/cmd_vel_joy` | `geometry_msgs/Twist` | Velocidad desde el mando PS4 |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | Velocidad desde Nav2 |
| `/odom` | `nav_msgs/Odometry` | Odometría de los encoders (o de Gazebo en simulación) |
| `/scan` | `sensor_msgs/LaserScan` | Escaneo láser virtual generado con la profundidad del Kinect |
| `/map` | `nav_msgs/OccupancyGrid` | Mapa generado por el SLAM |

## Calibración

- **Encoders:** los ticks por vuelta se midieron girando cada rueda 11 vueltas
  (izquierda: 7985, derecha: 4639). Se configuran en `launch_real.launch.py`.
- **Motores:** las constantes de *feedforward* y las ganancias PI están en
  `firmware/motor_controller.ino`. Se pueden ajustar en vivo por serial con
  `p <Kp> <Ki>`.
- **Kinect:** `kinect_ros2` publica la imagen RGB con marca de tiempo 0.
  `kinect_timestamp_fixer.py` la vuelve a publicar con la hora actual para que
  se pueda sincronizar con la profundidad.

## Autor

Sebastian Delgado — [github.com/chebazz](https://github.com/chebazz)

## Licencia

Apache 2.0. Ver [LICENSE.md](LICENSE.md).
