# ProjecteFinal (package `projecte_final`)

[English](#english) · [Español](#español)

---

## English

ROS 2 (Lyrical) workspace with the description, Gazebo simulation and
autonomous navigation (SLAM + Nav2 + ArUco pose correction) of the final-project robot: a
0.41 × 0.41 m platform with 4 × 80 mm mecanum wheels (omnidirectional) and 2
**RPLIDAR A1M8** lasers at opposite corners (front-right and rear-left), and a
front camera.
It is based on the MPO-500 code (`~/robotica_movil/mp500_description`), with
the package renamed to `projecte_final` (folder `src/ProjecteFinal`).

### Structure

The whole package is in `src/ProjecteFinal/`:

| Folder | Contents |
|---|---|
| `urdf/` | Robot description (`projecte_final.urdf.xacro`, `xacros/mecanum_wheel.xacro`, `xacros/lidar.xacro`) and meshes in `urdf/meshes/`: `robot_body.dae`, `mecanum_wheel_80mm_left.dae`, `mecanum_wheel_80mm_right.dae`, `lidar_case_sim.dae` (lidar with its case) |
| `world/` | Custom Gazebo world `warehouse.sdf` (internal name `my_world`): 36×26 m with offices, a hall and a warehouse, with 10 ArUco markers on the walls (textures in `world/aruco/`) |
| `config/` | `ros2_gz_bridge.yaml`, `slam_toolbox.yaml`, `nav2_params.yaml`, `aruco_markers.yaml` |
| `maps/` | Map built with SLAM using this robot (`my_map.yaml` + `my_map.pgm`) |
| `rviz/` | `projecte_final.rviz` (simulation), `slam.rviz`, `navigation.rviz` |
| `launch/` | `display`, `simulation`, `slam`, `localization`, `navigation`, `bringup` |
| `behavior_trees/` | `navigate_to_pose_keep_obstacles.xml` (custom BT for `bt_navigator`) |
| `scripts/` | `scan_merger.py`, `odometry.py`, `aruco_detector.py`, `aruco_localizer.py`, `waypoint_follower.py`, `waypoint_cmd.py` |

### Sensors and data flow

- Each RPLIDAR A1M8 is a 270° `gpu_lidar`, 541 samples, 10 Hz, range
  0.15–12 m. The real sensor covers 360°, but from the corner the inner
  quarter is blocked by the robot, so each one faces outwards diagonally
  (front-right at −45°, rear-left at 135°) and together they cover 360°. The
  laser plane is 0.15 m above the floor. The bridge publishes the raw scans on
  `/scan/front_raw` (frame `front_lidar_link`) and `/scan/rear_raw` (frame
  `rear_lidar_link`).
- **`scan_merger`**:
  1. Cleans each scan and republishes it on `/scan/front` and `/scan/rear`.
     Gazebo's `gpu_lidar` covers the 270° with internal 90° cameras, and the
     rays that fall exactly on the seams (−135°, −45°, 45° and 135°) sometimes
     return a distance that is too short. This created fake obstacles (the
     "rings" in the costmap), so these 4 rays are set to `inf`.
  2. Synchronises the two clean scans and merges them into a single 360°
     `/scan` (720 rays) with `frame_id` `base_footprint`. The position and
     orientation of each lidar are read from TF (URDF), not hard-coded.
- Who uses each scan:
  - `/scan` (merged): SLAM Toolbox, AMCL and the global costmap.
  - `/scan/front` + `/scan/rear`: the Nav2 local costmap (two observation
    sources).
- Gazebo's `MecanumDrive` plugin subscribes to `/cmd_vel`
  (`geometry_msgs/Twist`) and publishes `/odom`; the `JointStatePublisher`
  plugin publishes `/joint_states`. The **`odometry`** node turns `/odom` into
  the `odom → base_footprint` TF.
- The front camera (1280×720, 15 Hz, 60° horizontal FOV, 0.20 m above the
  floor) publishes `/camera/image` and `/camera/camera_info`. The
  **`aruco_detector`** node finds the markers in the image and
  **`aruco_localizer`** uses them to correct AMCL (see *ArUco markers*).

### Dependencies

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
                 ros-lyrical-slam-toolbox ros-lyrical-ros-gz \
                 ros-lyrical-teleop-twist-keyboard ros-lyrical-message-filters \
                 ros-lyrical-xacro ros-lyrical-joint-state-publisher \
                 ros-lyrical-rqt-image-view \
                 python3-opencv python3-numpy python3-yaml
```

`aruco_detector` needs OpenCV 4.7 or later (`cv2.aruco.ArucoDetector`).

Or with `rosdep` (installs what `package.xml` declares):

```bash
cd ~/robotica_movil/ProjecteFinal
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

### Build

```bash
cd ~/robotica_movil/ProjecteFinal
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select projecte_final
source install/setup.bash
```

Rebuild whenever you add new files (maps, launch, rviz, scripts).

In every new terminal, source both environments before running anything:

```bash
source /opt/ros/lyrical/setup.bash
source ~/robotica_movil/ProjecteFinal/install/setup.bash
```

Sourcing the workspace also sets `ROS_DOMAIN_ID=20`. A terminal where it has not
been sourced uses another domain and does not see the robot's topics.

### Usage

Each command goes in a different terminal. All launch files use
`use_sim_time:=true` by default.

#### 1. Simulation and teleoperation

```bash
ros2 launch projecte_final simulation.launch.py
```

Opens Gazebo, the ROS–Gazebo bridge, `robot_state_publisher`, `scan_merger`,
`odometry`, `aruco_detector` and RViz (`projecte_final.rviz`). Add `start_rviz:=false` to skip
RViz.

To drive the robot (keep this terminal focused):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Since the robot is omnidirectional, holding `Shift` moves it sideways.

#### 2. Build a map (SLAM)

```bash
ros2 launch projecte_final simulation.launch.py start_rviz:=false
ros2 launch projecte_final slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`slam.launch.py` starts SLAM Toolbox (`mapping` mode) with the merged scan
and opens RViz (`slam.rviz`). Drive around the world until it is covered and
save the map from the workspace root:

```bash
ros2 run nav2_map_server map_saver_cli -f src/ProjecteFinal/maps/my_map
```

#### 3. Autonomous navigation (saved map + AMCL + Nav2)

All at once:

```bash
ros2 launch projecte_final bringup.launch.py
```

Starts the simulation (without its RViz), `map_server` + AMCL,
`aruco_localizer` and Nav2, and opens RViz with `navigation.rviz` and a separate
`rqt_image_view` window with the camera image and the detected markers.

| Argument | Default | Effect |
|---|---|---|
| `map` | `maps/my_map.yaml` | Map to load. With another map use `aruco:=false` or update `config/aruco_markers.yaml` (see *ArUco markers*) |
| `aruco` | `true` | Start `aruco_localizer` (pose correction). The detector always runs |
| `camera_view` | `true` | Open the camera window |

Step-by-step equivalent, useful for debugging:

```bash
ros2 launch projecte_final simulation.launch.py start_rviz:=false
ros2 launch projecte_final localization.launch.py   # map_server + AMCL + aruco_localizer
ros2 launch projecte_final navigation.launch.py     # Nav2 + RViz (rviz:=false to skip it)
```

In RViz, with `map` as the fixed frame:

1. If needed, set the initial pose with **2D Pose Estimate** (AMCL defaults to
   0, 0, which is where the robot spawns).
2. Send a goal with **2D Goal Pose** (or **Nav2 Goal**).

Do not use teleop at the same time as Nav2: both would publish on `/cmd_vel`.

The global costmap's obstacle memory (see section 4) is only cleared by
`waypoint_follower.py`. If goals are sent from RViz without the follower, a
removed obstacle stays marked until Nav2 is restarted.

#### 4. Waypoint route

With `bringup` running and the robot localised:

```bash
ros2 run projecte_final waypoint_follower.py
```

The route covers the whole map (hall, warehouse and the three offices) in 10
points. At each one the robot stops 1 m from a wall and faces it: right in
front there is an ArUco marker (see *ArUco markers*). The points are in the
`WAYPOINTS` list in `scripts/waypoint_follower.py`, in route order:
`x`, `y` in metres (`map` frame), `yaw` in degrees (where the robot must face)
and `aruco` (the ID of the marker in front of it). The node sends the points
one by one to `NavigateToPose` and reports the current point.

**Aligning with the ArUco.** Nav2's goal checker accepts up to 14° of
orientation error, and the robot usually arrives about 13° off. So, on
reaching a point, the node rotates the robot in place (Nav2 `spin` behavior)
until the error is below 3° (`ALIGN_TOLERANCE`), so the camera sees the ArUco
head-on. The orientation comes from localisation (TF `map → base_footprint`).
It then calls `/aruco_localizer/correct` to correct the pose with the marker
and, if that succeeds, aligns again with the corrected pose. If the service is
not available or no marker is seen, it logs a warning and the route continues.

**Extra commands.** When the route ends, the node does not exit: it waits for
commands and runs them in order. Commands received during the route are
queued and run when it finishes.

```bash
ros2 run projecte_final waypoint_cmd.py go 8        # go back to point 8 (in front of ArUco 8) and align
ros2 run projecte_final waypoint_cmd.py go 4.5 -2   # go to map point (x, y), facing the direction of travel
ros2 run projecte_final waypoint_cmd.py             # interactive mode: type commands, `q` to quit
```

Commands go through the `/waypoint_commands` topic (`std_msgs/String`,
Reliable and Volatile: a restarted follower does not replay old commands).
The follower rejects, and says so in its log, points outside the 1–10 range
and coordinates outside the map or inside an obstacle (for example
`go 20 20`: the world spans −18 to 18 m in x and −13 to 13 m in y).
`waypoint_cmd.py` checks the format, the 1–10 range and that coordinates are
finite numbers; whether the point is inside the map is checked by
`waypoint_follower`, and the result shows in its terminal.

**Obstacle memory.** The global costmap's `obstacle_layer` has
`clearing: false`: whatever the lasers detect stays marked for the whole leg,
even if it is later seen from another angle. This way the planner does not
retry a passage it already knows is blocked (before, it could get stuck in an
infinite loop). The BT `behavior_trees/navigate_to_pose_keep_obstacles.xml`
never clears the global costmap either (Nav2's default BT does so during
recoveries).

- On reaching each point, the node clears this layer and the current scan
  marks again what is still visible: obstacles no longer seen disappear.
- If there is no path to the next point, the robot stops and an
  **ALERTA: TODOS LOS CAMINOS BLOQUEADOS** ("all paths blocked"; the node logs
  are in Spanish) appears in the terminal with the time and the robot position (from `/amcl_pose`), asking someone to remove the obstacles.
  Every 5 s the node clears the memory of the area the lasers see (6 × 6 m
  around the robot) and searches for a path again: if someone removed an
  obstacle in view, the route resumes right away.
- If it is still blocked after `RECHECK_PERIOD` (60 s), it also forgets the
  obstacles it cannot see and replans. If it finds a path, it goes to check
  those places; if they are all still blocked, it marks them again, runs out
  of options and raises a new alert. After `MAX_RECHECKS` (3) failed checks in
  a row towards the same point, it stops looping and waits in place.
- If it does not reach the point within `GIVE_UP_TIME` (600 s of simulation
  time), it gives up on it (checked between attempts, so a leg already in
  progress is not interrupted): the route continues with the next point and a
  command moves on to the next one in the queue.
  All these constants are at the top of `scripts/waypoint_follower.py`.
- If there is a path but Nav2 fails to reach it after 3 retries, it says so in
  the log and waits 60 s before trying again.

#### 5. ArUco markers

There are 10 ArUco markers from the `DICT_5X5_1000` dictionary (IDs 1–10,
100 mm side plus a one-module white margin) mounted vertically on the walls
of `warehouse.sdf`, one in front of each route point. The robot reads them with
its camera to correct the drift of AMCL.

**`aruco_detector`** (started by `simulation.launch.py`) computes the camera
pose relative to each marker. It only searches for the yaw, because the camera
is horizontal. It publishes:

| Topic | Type | Contents |
|---|---|---|
| `/aruco/camera_pose` | `geometry_msgs/PoseStamped` | Camera pose in the marker frame (`frame_id` `aruco_<ID>`; it is not a TF frame) |
| `/aruco/id` | `std_msgs/Int32` | ID of each marker seen |
| `/aruco/image` | `sensor_msgs/Image` | Image with the markers drawn (only if someone is subscribed) |

**`aruco_localizer`** (started by `localization.launch.py`) turns that pose into
the robot pose in `map` and publishes it on `/initialpose`, which resets AMCL
around it. There are two ways to correct:

- **Continuous** (parameter `continuous`, `true` by default): at most every
  2.5 s, with the robot moving slowly (≤ 0.2 m/s and ≤ 0.3 rad/s) and only if
  the error is at least 5 cm or 2°.
- **On request**: averages the readings of the last second. This is what
  `waypoint_follower.py` uses at each point.

  ```bash
  ros2 service call /aruco_localizer/correct std_srvs/srv/Trigger
  ```

Markers more than 2.5 m away or seen at more than 40° are ignored. Corrections
over 1 m or 15° are only accepted if the marker gives the same pose for 1 s.
These limits are constants at the top of `scripts/aruco_localizer.py`.

**Marker positions.** `config/aruco_markers.yaml` holds the position of each
marker in the `map` frame of `my_map`, not in the Gazebo world: they differ by
up to about 10 cm. They are only valid for that map. If the map is rebuilt or
another one is used, update them; otherwise the corrections will be wrong.

- Each marker is a static model `aruco_<ID>`: a 2 mm plate without collision,
  attached to the wall with its centre 0.17 m above the floor, slightly below
  the robot camera (about 0.20 m).
- The textures are in `world/aruco/aruco_<ID>.png`, generated from the
  original SVGs. Gazebo finds them with `model://projecte_final/world/aruco/...`.
- The robot stops 1 m from the marker: it sees it centred and straight
  (checked with a test camera and `cv2.aruco`, which reads all 10 IDs
  correctly).

| ID | Robot point (x, y, yaw) | Wall |
|---|---|---|
| 1 | 4.9, −5.0, 0° | `wall_15` (hall, east wall) |
| 2 | 7.5, 10.5, 0° | west end of `shelf_5` (north warehouse) |
| 3 | 12.0, 11.9, 90° | north outer wall (warehouse) |
| 4 | 3.0, 11.9, 90° | north outer wall (hall) |
| 5 | −16.9, 9.5, 180° | west outer wall (north office) |
| 6 | −8.0, 2.9, 90° | `wall_9` (central office) |
| 7 | −15.1, −0.25, 0° | `wall_12` (west room) |
| 8 | −13.47, −10.03, 135° | `wall_14`, diagonal (south office) |
| 9 | −2.5, −11.9, −90° | south outer wall (hall) |
| 10 | −4.9, 6.0, 180° | `wall_6` (hall, west wall) |

#### 6. Model only (without Gazebo)

```bash
ros2 launch projecte_final display.launch.py
```

### Checks

```bash
ros2 topic hz /scan/front_raw    # raw, from Gazebo
ros2 topic hz /scan/front        # clean
ros2 topic hz /scan/rear
ros2 topic hz /scan
ros2 topic echo /odom
ros2 topic hz /camera/image
ros2 topic echo /aruco/id
ros2 run tf2_ros tf2_echo map base_footprint
```

### Notes

- Do not run `slam.launch.py` together with `localization.launch.py` or
  `bringup.launch.py`: both publish `map → odom`.
- Do not run any other simulation (for example the MP400 or MPO-500 one) at
  the same time: it would duplicate `/odom`, `/cmd_vel`, TF and `/clock`.
- The map origin is where the robot was when SLAM started. AMCL's
  `initial_pose` 0, 0 is only correct if the robot always spawns in the same
  place. If the map is rebuilt, `config/aruco_markers.yaml` must be updated too.
- `simulation.launch.py` sets `GZ_PARTITION=projecte_final`. To use `gz`
  tools from another terminal: `export GZ_PARTITION=projecte_final`.
- Nav2 publishes `Twist` (not `TwistStamped`) on `/cmd_vel`
  (`enable_stamped_cmd_vel: false` in `nav2_params.yaml`), which is what the
  Gazebo bridge expects and what `teleop_twist_keyboard` sends by default.
- The lasers ignore anything closer than 0.15 m (A1M8 minimum range).
- Nav2 uses a square 0.42 × 0.42 m footprint. `inflation_radius`: 1.45 m in
  the global costmap (cost_scaling_factor 2.0), so the route goes through the
  middle of corridors, and 0.8 m in the local one (factor 3.0), only to avoid
  collisions. AMCL, SLAM and the local costmap limit the range to 12 m.
- Error `No module named 'nav2_common'`: the system Nav2 packages are missing.
  Install the dependencies (*Dependencies* section) and rebuild.

To stop each process, press `Ctrl+C` in its terminal.

### License

Copyright (c) 2026 ElectricGhost16. All rights reserved. See [LICENSE](LICENSE).

---

## Español

Espacio de trabajo ROS 2 (Lyrical) con la descripción, la simulación en
Gazebo y la navegación autónoma (SLAM + Nav2 + corrección de la posición con
ArUco) del robot del proyecto final:
plataforma de 0,41 × 0,41 m con 4 ruedas mecanum de 80 mm (omnidireccional) y
2 láseres **RPLIDAR A1M8** en dos esquinas opuestas (delante-derecha y
detrás-izquierda), y una cámara frontal. Parte del código del MPO-500
(`~/robotica_movil/mp500_description`), con el paquete renombrado a
`projecte_final` (carpeta `src/ProjecteFinal`).

### Estructura

Todo el paquete está en `src/ProjecteFinal/`:

| Carpeta | Contenido |
|---|---|
| `urdf/` | Descripción del robot (`projecte_final.urdf.xacro`, `xacros/mecanum_wheel.xacro`, `xacros/lidar.xacro`) y mallas en `urdf/meshes/`: `robot_body.dae`, `mecanum_wheel_80mm_left.dae`, `mecanum_wheel_80mm_right.dae`, `lidar_case_sim.dae` (lidar con su carcasa) |
| `world/` | Mundo propio de Gazebo `warehouse.sdf` (nombre interno `my_world`): 36×26 m con oficinas, vestíbulo y almacén, con 10 marcadores ArUco en las paredes (texturas en `world/aruco/`) |
| `config/` | `ros2_gz_bridge.yaml`, `slam_toolbox.yaml`, `nav2_params.yaml`, `aruco_markers.yaml` |
| `maps/` | Mapa generado con SLAM con este robot (`my_map.yaml` + `my_map.pgm`) |
| `rviz/` | `projecte_final.rviz` (simulación), `slam.rviz`, `navigation.rviz` |
| `launch/` | `display`, `simulation`, `slam`, `localization`, `navigation`, `bringup` |
| `behavior_trees/` | `navigate_to_pose_keep_obstacles.xml` (BT propio del `bt_navigator`) |
| `scripts/` | `scan_merger.py`, `odometry.py`, `aruco_detector.py`, `aruco_localizer.py`, `waypoint_follower.py`, `waypoint_cmd.py` |

### Sensores y flujo de datos

- Cada RPLIDAR A1M8 es un `gpu_lidar` de 270°, 541 muestras, 10 Hz y rango
  0,15–12 m. El sensor real cubre 360°, pero desde la esquina el cuarto
  interior queda tapado por el robot, así que cada uno mira hacia fuera en
  diagonal (delante-derecha a −45°, detrás-izquierda a 135°) y entre los dos
  cubren los 360°. El plano láser está a 0,15 m del suelo. El bridge los
  publica en bruto en `/scan/front_raw` (frame `front_lidar_link`) y
  `/scan/rear_raw` (frame `rear_lidar_link`).
- **`scan_merger`**:
  1. Limpia cada scan y lo republica en `/scan/front` y `/scan/rear`. El
     `gpu_lidar` de Gazebo cubre los 270° con cámaras internas de 90°, y los
     rayos que caen justo en las uniones (−135°, −45°, 45° y 135°) a veces
     dan una distancia demasiado corta. Esto creaba obstáculos falsos (los
     "anillos" del costmap), así que estos 4 rayos se ponen a `inf`.
  2. Sincroniza los dos scans limpios y los fusiona en un único `/scan` de
     360° (720 rayos) con `frame_id` `base_footprint`. La posición y
     orientación de cada lidar se leen de la TF (URDF), no están escritas en
     el código.
- Quién usa cada scan:
  - `/scan` (combinado): SLAM Toolbox, AMCL y el costmap global.
  - `/scan/front` + `/scan/rear`: el costmap local de Nav2 (dos fuentes de
    observación).
- El plugin `MecanumDrive` de Gazebo recibe `/cmd_vel`
  (`geometry_msgs/Twist`) y publica `/odom`; el plugin `JointStatePublisher`
  publica `/joint_states`. El nodo **`odometry`** convierte `/odom` en la TF
  `odom → base_footprint`.
- La cámara frontal (1280×720, 15 Hz, 60° de campo de visión horizontal, a
  0,20 m del suelo) publica `/camera/image` y `/camera/camera_info`. El nodo
  **`aruco_detector`** busca los marcadores en la imagen y **`aruco_localizer`**
  los usa para corregir AMCL (ver *Marcadores ArUco*).

### Dependencias

```bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
                 ros-lyrical-slam-toolbox ros-lyrical-ros-gz \
                 ros-lyrical-teleop-twist-keyboard ros-lyrical-message-filters \
                 ros-lyrical-xacro ros-lyrical-joint-state-publisher \
                 ros-lyrical-rqt-image-view \
                 python3-opencv python3-numpy python3-yaml
```

`aruco_detector` necesita OpenCV 4.7 o posterior (`cv2.aruco.ArucoDetector`).

O bien, con `rosdep` (instala lo que declara `package.xml`):

```bash
cd ~/robotica_movil/ProjecteFinal
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

### Compilar

```bash
cd ~/robotica_movil/ProjecteFinal
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select projecte_final
source install/setup.bash
```

Hay que volver a compilar si añades ficheros nuevos (mapas, launch, rviz,
scripts).

En cada terminal nueva, carga los dos entornos antes de ejecutar nada:

```bash
source /opt/ros/lyrical/setup.bash
source ~/robotica_movil/ProjecteFinal/install/setup.bash
```

Al cargar el espacio de trabajo también se fija `ROS_DOMAIN_ID=20`. Una terminal
donde no se haya cargado usa otro dominio y no ve los topics del robot.

### Uso

Cada comando va en una terminal distinta. Todos los launch usan
`use_sim_time:=true` por defecto.

#### 1. Simulación y teleoperación

```bash
ros2 launch projecte_final simulation.launch.py
```

Abre Gazebo, el bridge ROS–Gazebo, `robot_state_publisher`, `scan_merger`,
`odometry`, `aruco_detector` y RViz (`projecte_final.rviz`). Añade `start_rviz:=false` para no
abrir RViz.

Para mover el robot (mantén esta terminal enfocada):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Como el robot es omnidireccional, con la tecla `Shift` pulsada se puede
desplazar lateralmente.

#### 2. Crear un mapa (SLAM)

```bash
ros2 launch projecte_final simulation.launch.py start_rviz:=false
ros2 launch projecte_final slam.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`slam.launch.py` arranca SLAM Toolbox (modo `mapping`) con el scan combinado
y abre RViz (`slam.rviz`). Conduce por el mundo hasta cubrirlo y guarda el
mapa desde la raíz del espacio de trabajo:

```bash
ros2 run nav2_map_server map_saver_cli -f src/ProjecteFinal/maps/my_map
```

#### 3. Navegación autónoma (mapa guardado + AMCL + Nav2)

Todo de una vez:

```bash
ros2 launch projecte_final bringup.launch.py
```

Arranca la simulación (sin su RViz), `map_server` + AMCL, `aruco_localizer` y
Nav2, y abre RViz con `navigation.rviz` y una ventana aparte de `rqt_image_view`
con la imagen de la cámara y los marcadores detectados.

| Argumento | Por defecto | Efecto |
|---|---|---|
| `map` | `maps/my_map.yaml` | Mapa que se carga. Con otro mapa, usa `aruco:=false` o actualiza `config/aruco_markers.yaml` (ver *Marcadores ArUco*) |
| `aruco` | `true` | Arranca `aruco_localizer` (corrección de la posición). El detector funciona siempre |
| `camera_view` | `true` | Abre la ventana de la cámara |

Equivalente por partes, útil para depurar:

```bash
ros2 launch projecte_final simulation.launch.py start_rviz:=false
ros2 launch projecte_final localization.launch.py   # map_server + AMCL + aruco_localizer
ros2 launch projecte_final navigation.launch.py     # Nav2 + RViz (rviz:=false para no abrirlo)
```

En RViz, con `map` como frame fijo:

1. Si hace falta, indica la posición inicial con **2D Pose Estimate** (AMCL
   la pone por defecto en 0, 0, que es donde aparece el robot).
2. Envía un destino con **2D Goal Pose** (o **Nav2 Goal**).

No uses el teleop a la vez que Nav2: ambos publicarían en `/cmd_vel`.

La memoria de obstáculos del costmap global (ver el apartado 4) solo la vacía
`waypoint_follower.py`. Si se envían destinos desde RViz sin el follower, un
obstáculo retirado sigue marcado hasta que se reinicia Nav2.

#### 4. Ruta de waypoints

Con el `bringup` en marcha y el robot localizado:

```bash
ros2 run projecte_final waypoint_follower.py
```

La ruta recorre todo el mapa (vestíbulo, almacén y las tres oficinas) en 10
puntos. En cada uno el robot se para a 1 m de una pared y la mira de frente:
justo delante hay un marcador ArUco (ver *Marcadores ArUco*). Los puntos
están en la lista `WAYPOINTS` de `scripts/waypoint_follower.py`, en el orden de
la ruta: `x`, `y` en metros (frame `map`), `yaw` en grados (hacia dónde debe
mirar el robot) y `aruco` (el ID del marcador que tiene delante). El nodo
envía los puntos uno a uno a `NavigateToPose` e informa del punto actual.

**Alineación con el ArUco.** El goal checker de Nav2 acepta hasta 14° de
error de orientación, y el robot suele llegar desviado unos 13°. Por eso, al
llegar a un punto, el nodo gira el robot sobre sí mismo (behavior `spin` de
Nav2) hasta que el error es menor de 3° (`ALIGN_TOLERANCE`), para que la cámara
vea el ArUco de frente. La orientación la da la localización (TF
`map → base_footprint`). Después llama a `/aruco_localizer/correct` para corregir
la posición con el marcador y, si lo consigue, se vuelve a alinear con la
posición corregida. Si el servicio no está disponible o no se ve ningún
marcador, lo avisa en el log y la ruta continúa.

**Comandos extra.** Cuando termina la ruta, el nodo no se cierra: espera
comandos y los ejecuta en orden. Los comandos que llegan durante la ruta se
guardan en la cola y se ejecutan cuando termina.

```bash
ros2 run projecte_final waypoint_cmd.py go 8        # vuelve al punto 8 (delante del ArUco 8) y se alinea
ros2 run projecte_final waypoint_cmd.py go 4.5 -2   # va al punto (x, y) del mapa, mirando hacia donde avanza
ros2 run projecte_final waypoint_cmd.py             # modo interactivo: escribe comandos, `q` para salir
```

Los comandos van por el topic `/waypoint_commands` (`std_msgs/String`,
Reliable y Volatile: un follower reiniciado no repite comandos viejos). El
follower rechaza, y lo indica en su log, los puntos fuera del rango 1–10 y
las coordenadas fuera del mapa o dentro de un obstáculo (por ejemplo
`go 20 20`: el mundo va de −18 a 18 m en x y de −13 a 13 m en y).
`waypoint_cmd.py` comprueba el formato, el rango 1–10 y que las coordenadas
sean números finitos; si el punto está dentro del mapa lo comprueba el
`waypoint_follower`, y el resultado se ve en su terminal.

**Memoria de obstáculos.** La capa `obstacle_layer` del costmap global tiene
`clearing: false`: lo que detectan los láseres queda marcado durante todo el
tramo, aunque después se vea desde otro ángulo. Así el planificador no vuelve
a probar un paso que ya sabe cerrado (antes podía entrar en un bucle
infinito). El BT `behavior_trees/navigate_to_pose_keep_obstacles.xml` tampoco
vacía nunca el costmap global (el BT por defecto de Nav2 sí lo hace en las
recuperaciones).

- Al llegar a cada punto, el nodo vacía esta capa y el scan actual vuelve a
  marcar lo que todavía se ve: los obstáculos que ya no se ven desaparecen.
- Si no hay ningún camino hacia el punto siguiente, el robot se para y sale
  una **ALERTA: TODOS LOS CAMINOS BLOQUEADOS** en el terminal con la hora y la
  posición del robot (de `/amcl_pose`), pidiendo que alguien retire los
  obstáculos. Cada 5 s el nodo borra la memoria de la zona que ven los
  láseres (6 × 6 m alrededor del robot) y vuelve a buscar camino: si alguien
  ha retirado un obstáculo a la vista, retoma la ruta enseguida.
- Si pasado `RECHECK_PERIOD` (60 s) sigue bloqueado, olvida también los
  obstáculos que no ve y vuelve a planificar. Si encuentra camino, va a
  comprobar esos lugares; si todos siguen cerrados, los vuelve a marcar, se
  queda sin opciones y da una alerta nueva. Tras `MAX_RECHECKS` (3)
  comprobaciones seguidas sin éxito hacia el mismo punto, deja de dar vueltas
  y espera parado.
- Si en `GIVE_UP_TIME` (600 s de simulación) no llega al punto, lo abandona (se
  comprueba entre intentos: no interrumpe un tramo en marcha):
  la ruta continúa con el punto siguiente y un comando pasa al siguiente de la
  cola.
  Todas estas constantes están al principio de `scripts/waypoint_follower.py`.
- Si hay camino pero Nav2 no consigue llegar después de 3 reintentos, lo
  indica en el log y espera 60 s antes de volver a intentarlo.

#### 5. Marcadores ArUco

Hay 10 marcadores ArUco del diccionario `DICT_5X5_1000` (ID 1–10, 100 mm de
lado más un margen blanco de un módulo) pegados en vertical en las paredes de
`warehouse.sdf`, uno delante de cada punto de la ruta. El robot los lee con la
cámara para corregir la deriva de AMCL.

**`aruco_detector`** (lo arranca `simulation.launch.py`) calcula la posición de la
cámara respecto a cada marcador. Solo busca el yaw, porque la cámara está
horizontal. Publica:

| Topic | Tipo | Contenido |
|---|---|---|
| `/aruco/camera_pose` | `geometry_msgs/PoseStamped` | Pose de la cámara en el frame del marcador (`frame_id` `aruco_<ID>`; no es un frame de la TF) |
| `/aruco/id` | `std_msgs/Int32` | ID de cada marcador visto |
| `/aruco/image` | `sensor_msgs/Image` | Imagen con los marcadores dibujados (solo si hay alguien suscrito) |

**`aruco_localizer`** (lo arranca `localization.launch.py`) convierte esa pose en
la del robot en `map` y la publica en `/initialpose`, que reinicia AMCL
alrededor de ella. Hay dos formas de corregir:

- **Continua** (parámetro `continuous`, `true` por defecto): como mucho cada
  2,5 s, con el robot a poca velocidad (≤ 0,2 m/s y ≤ 0,3 rad/s) y solo si el
  error es de al menos 5 cm o 2°.
- **A petición**: hace la media de las lecturas del último segundo. Es la que
  usa `waypoint_follower.py` en cada punto.

  ```bash
  ros2 service call /aruco_localizer/correct std_srvs/srv/Trigger
  ```

Se ignoran los marcadores a más de 2,5 m o vistos con más de 40°. Las
correcciones de más de 1 m o 15° solo se aceptan si el marcador da la misma pose
durante 1 s. Estos límites son constantes al principio de
`scripts/aruco_localizer.py`.

**Posición de los marcadores.** `config/aruco_markers.yaml` guarda la posición de
cada marcador en el frame `map` de `my_map`, no en el mundo de Gazebo: difieren
hasta unos 10 cm. Solo valen para ese mapa. Si se rehace el mapa o se usa otro,
hay que actualizarlas; si no, las correcciones serán erróneas.

- Cada marcador es un modelo estático `aruco_<ID>`: una placa de 2 mm sin
  colisión, pegada a la pared y con el centro a 0,17 m del suelo, un poco por
  debajo de la cámara del robot (a unos 0,20 m).
- Las texturas están en `world/aruco/aruco_<ID>.png`, generadas a partir de
  los SVG originales. Gazebo las encuentra con
  `model://projecte_final/world/aruco/...`.
- El robot se para a 1 m del marcador: lo ve centrado y recto (comprobado con
  una cámara de prueba y `cv2.aruco`, que lee los 10 ID correctamente).

| ID | Punto del robot (x, y, yaw) | Pared |
|---|---|---|
| 1 | 4,9, −5,0, 0° | `wall_15` (vestíbulo, pared este) |
| 2 | 7,5, 10,5, 0° | extremo oeste de `shelf_5` (almacén norte) |
| 3 | 12,0, 11,9, 90° | pared exterior norte (almacén) |
| 4 | 3,0, 11,9, 90° | pared exterior norte (vestíbulo) |
| 5 | −16,9, 9,5, 180° | pared exterior oeste (oficina norte) |
| 6 | −8,0, 2,9, 90° | `wall_9` (oficina central) |
| 7 | −15,1, −0,25, 0° | `wall_12` (sala oeste) |
| 8 | −13,47, −10,03, 135° | `wall_14`, diagonal (oficina sur) |
| 9 | −2,5, −11,9, −90° | pared exterior sur (vestíbulo) |
| 10 | −4,9, 6,0, 180° | `wall_6` (vestíbulo, pared oeste) |

#### 6. Solo el modelo (sin Gazebo)

```bash
ros2 launch projecte_final display.launch.py
```

### Comprobaciones

```bash
ros2 topic hz /scan/front_raw    # en bruto, desde Gazebo
ros2 topic hz /scan/front        # limpio
ros2 topic hz /scan/rear
ros2 topic hz /scan
ros2 topic echo /odom
ros2 topic hz /camera/image
ros2 topic echo /aruco/id
ros2 run tf2_ros tf2_echo map base_footprint
```

### Notas

- No ejecutes `slam.launch.py` a la vez que `localization.launch.py` o
  `bringup.launch.py`: ambos publican `map → odom`.
- No ejecutes ninguna otra simulación (por ejemplo, la del MP400 o la del
  MPO-500) a la vez: duplicaría `/odom`, `/cmd_vel`, TF y `/clock`.
- El mapa tiene el origen donde estaba el robot al empezar el SLAM. La
  `initial_pose` 0, 0 de AMCL solo es correcta si el robot aparece siempre en
  el mismo sitio. Si se rehace el mapa, hay que actualizar también
  `config/aruco_markers.yaml`.
- `simulation.launch.py` fija `GZ_PARTITION=projecte_final`. Para usar
  herramientas `gz` desde otra terminal: `export GZ_PARTITION=projecte_final`.
- Nav2 publica `Twist` (no `TwistStamped`) en `/cmd_vel`
  (`enable_stamped_cmd_vel: false` en `nav2_params.yaml`), que es lo que
  espera el bridge de Gazebo y lo que envía `teleop_twist_keyboard` por
  defecto.
- Los láseres ignoran lo que está a menos de 0,15 m (rango mínimo del A1M8).
- Nav2 usa un footprint cuadrado de 0,42 × 0,42 m. `inflation_radius`:
  1,45 m en el costmap global (cost_scaling_factor 2.0), para que la ruta
  pase por el centro de los pasillos, y 0,8 m en el local (factor 3.0), solo
  para no chocar. AMCL, SLAM y el costmap local limitan el rango a 12 m.
- Error `No module named 'nav2_common'`: faltan los paquetes de Nav2 del
  sistema. Instala las dependencias (sección *Dependencias*) y vuelve a
  compilar.

Para detener cada proceso, pulsa `Ctrl+C` en su terminal.

### Licencia

Copyright (c) 2026 ElectricGhost16. Todos los derechos reservados. Ver
[LICENSE](LICENSE).
