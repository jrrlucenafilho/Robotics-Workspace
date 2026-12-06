# Robotics-Workspace — Práticas de Robótica (UFPB)

Workspace ROS 2 Humble + Gazebo Classic com o robô diferencial usado nas
práticas **01, 02, 03, 04, 05.1 e 05.2**.

- **Atividade 1:** pacote `model_description` com modelo SDF, malhas
  COLLADA e launch do Gazebo.
- **Atividades 2 a 5.2:** pacote `robotica_praticas` com URDF,
  `ros2_control`, controle de trajetória, sensores, EKF e SLAM.

> O pacote `robotica_praticas` ainda mantém um SDF de referência em
> `models/robot_base/`. O modelo oficial da Atividade 1 agora é o
> `model_description`.

Cada atividade tem um roteiro de gravação local (não versionado — veja o
`.gitignore`), em `Atividade X/roteiro.md`.

## Organização por atividade

Cada pasta `Atividade X/` contém:

- o PDF original da prática;
- o `roteiro.md` de gravação (local, não versionado);
- `codigo/`, um **snapshot compilável** do workspace com os arquivos
  usados naquela atividade e um `README.md` próprio.

A fonte canônica de desenvolvimento continua sendo `ros2_ws/`. Para
atualizar os snapshots depois de alterar o código central:

```bash
./tools/sync_activity_folders.sh
```

Os snapshots não incluem `build/`, `install/` nem `log/`; cada um pode ser
compilado separadamente com `colcon build --symlink-install`.

---

## 1. O que foi implementado

Dois pacotes: `model_description` (Atividade 1) e `robotica_praticas`
(Atividades 2 a 5.2).

| Recurso | Onde |
|---|---|
| Modelo SDF da Atividade 1 | `src/model_description/models/model_description/model.sdf` |
| Malhas COLLADA do robô | `src/model_description/models/model_description/meshes/*.dae` |
| Launch da Atividade 1 | `src/model_description/launch/gazebo.launch.py` |
| Modelo URDF do robô (rodas, castor, IMU, GPS, câmera e lidar) | `src/robotica_praticas/urdf/robot.urdf.xacro` |
| SDF de referência da prática 01 | `src/robotica_praticas/models/robot_base/` |
| Controle `diff_drive_controller` via `gazebo_ros2_control` | `config/controllers.yaml` |
| Teleoperação por teclado | `atividade2.launch.py` + `teleop_twist_keyboard` |
| Controle de pose contínuo e em 3 manobras (bônus) | `robotica_praticas/pose_controller.py` |
| Missão por waypoints em YAML | `robotica_praticas/waypoint_follower.py` |
| Trajetória em 8 (malha aberta, realimentada e feedforward) | `robotica_praticas/figure8.py` |
| Sensores com ruído gaussiano | `urdf/robot.urdf.xacro` |
| Conversão GPS lat/lon/alt → X/Y/Z | `robotica_praticas/gps_to_xyz.py` |
| Fusão simples odom + IMU (Atividade 4) | `robotica_praticas/sensor_pose.py` |
| Filtro de Kalman `robot_localization` (Atividade 5.1) | `config/ekf.yaml` |
| SLAM 2D `slam_toolbox` (Atividade 5.2) | `config/slam_toolbox_*.yaml` |
| Mundos de simulação | `worlds/empty.world`, `worlds/slam_room.world` |
| Configurações de RViz | `rviz/*.rviz` |

O robô tem rodas com raio `0.06 m`, separação `0.34 m`, chassi de
`0.36 × 0.30 × 0.10 m` e roda castor traseira. O `diff_drive_controller`
publica odometria em `/diff_drive_controller/odom`; uma ponte publica a
odometria padrão em `/odom` e a TF `odom → base_footprint`. O comando padrão
`/cmd_vel` é relayado para `/diff_drive_controller/cmd_vel_unstamped`.

---

## 2. Dependências

Se o ambiente já tiver os pacotes ROS instalados, pule para a seção 3.

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros2-control \
                 ros-humble-diff-drive-controller \
                 ros-humble-controller-manager \
                 ros-humble-robot-state-publisher \
                 ros-humble-xacro \
                 ros-humble-teleop-twist-keyboard \
                 ros-humble-robot-localization \
                 ros-humble-slam-toolbox \
                 ros-humble-nav2-map-server \
                 ros-humble-rviz2
```

PlotJuggler (opcional, mas usado nos vídeos):

```bash
sudo apt install ros-humble-plotjuggler-ros
```

Neste ambiente, `robot_localization`, `slam_toolbox`, `nav2_map_server` e
`plotjuggler_ros` já foram instalados **via apt** em `/opt/ros/humble`.
O `external_deps.sh` agora é opcional: ele detecta os pacotes do sistema e
apenas configura um perfil FastDDS só UDP (`fastdds_udp.xml`), evitando
erros de shared memory em reinicializações rápidas do Gazebo. Se os pacotes
não estiverem no sistema, ele usa o prefixo local `~/.local/ros2_extra`.

```bash
source ros2_ws/external_deps.sh   # opcional/recomendado
```

---

## 3. Compilar

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
source external_deps.sh          # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
```

> **Atenção:** o caminho do workspace contém acento (`Robótica`). O
> `gazebo_ros2_control` não lida bem com caminhos não-ASCII no arquivo de
> parâmetros dos controladores. Por isso o launch copia
> `controllers.yaml` para `/tmp/robotica_praticas_controllers.yaml` e
> minifica o URDF antes de publicá-lo. Se você mover o workspace, o launch
> continua funcionando.

---

## 4. Comandos rápidos

Sempre em um terminal novo:

```bash
cd ros2_ws
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
source install/setup.bash
```

### Atividade 1 — modelo SDF com malhas

```bash
ros2 launch model_description gazebo.launch.py
# opcional:
ros2 launch model_description gazebo.launch.py teleop:=true
```

### Atividade 2 — velocidade e teleoperação

```bash
ros2 launch robotica_praticas atividade2.launch.py
# em outro terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Atividade 3 — pose, waypoints e trajetória em 8

```bash
# controle de pose contínuo (use a ferramenta 2D Goal Pose do RViz)
ros2 launch robotica_praticas atividade3.launch.py demo:=pose

# bônus: rotação, translação, rotação
ros2 launch robotica_praticas atividade3.launch.py demo:=pose pose_mode:=three_step

# missão por waypoints
ros2 launch robotica_praticas atividade3.launch.py demo:=waypoints

# trajetória em 8 + PlotJuggler (um comando)
ros2 launch robotica_praticas atividade3.launch.py \
  demo:=figure8 figure8_mode:=feedforward plotjuggler:=true rviz:=false

# comparações
ros2 launch robotica_praticas atividade3.launch.py demo:=figure8 figure8_mode:=open_loop  csv_path:=/tmp/fig8_open.csv
ros2 launch robotica_praticas atividade3.launch.py demo:=figure8 figure8_mode:=feedback   csv_path:=/tmp/fig8_fb.csv

# Omega/periodos sobrescritos para uma rodada rápida
# periods:=1.0 faz só uma volta e para no FIM; para o demo normal,
# omita periods ou use periods:=2.0.
ros2 launch robotica_praticas atividade3.launch.py \
  demo:=figure8 figure8_mode:=feedforward \
  omega:=0.7 periods:=1.0 csv_path:=/tmp/fig8_omega_07.csv

# bônus: encontra o maior Omega que ainda segue a trajetória
./tools/sweep_omega.sh
# ou: OMEGA_START=0.3 OMEGA_END=1.2 OMEGA_STEP=0.1 \
#     POS_LIMIT=0.30 THETA_LIMIT=0.40 ./tools/sweep_omega.sh
```



### Atividade 4 — sensores e trajetória realista

```bash
# visualizar câmera/lidar no mundo com obstáculos (sem a trajetória em 8)
ros2 launch robotica_praticas atividade4.launch.py \
  world:=slam_room.world run_figure8:=false teleop:=true

# trajetória em 8 com fusão odom+IMU no mundo vazio
ros2 launch robotica_praticas atividade4.launch.py

# aumentando o ruído (trajetória no mundo vazio)
ros2 launch robotica_praticas atividade4.launch.py \
  lidar_noise:=0.08 imu_noise:=0.05 imu_orientation_noise:=0.05 \
  gps_noise:=1.0 camera_noise:=0.05

# o launch grava IMU/GPS em /tmp/atividade4_sensores.csv;
# abra o CSV já carregado no PlotJuggler:
ros2 run plotjuggler plotjuggler -d /tmp/atividade4_sensores.csv
```

### Atividade 5.1 — filtro de Kalman

```bash
ros2 launch robotica_praticas atividade5_1.launch.py

# com ruído na odometria e na IMU
ros2 launch robotica_praticas atividade5_1.launch.py \
  odom_noise:=true odom_noise_xy:=0.2 odom_noise_yaw:=0.2 \
  imu_noise:=0.05 imu_orientation_noise:=0.05 \
  state_csv_path:=/tmp/atividade5_1_estados_noise.csv

# CSV de uma execução real, já com groundtruth/bruta/EKF/desejada:
ros2 run plotjuggler plotjuggler \
  -d "$HOME/Desktop/Robótica/Robotics-Workspace/Atividade 5.1/atividade5_1_estados.csv"

# CSV de uma execução com ruído, já limpo:
ros2 run plotjuggler plotjuggler \
  -d "$HOME/Desktop/Robótica/Robotics-Workspace/Atividade 5.1/atividade5_1_estados_noise.csv"

# o launch também grava /tmp/atividade5_1_estados.csv durante a execução;
# use record_states:=false para desligar ou state_csv_path:=... para mudar.
# Se um CSV ao vivo tiver "nan" no início e o PlotJuggler não deixar
# arrastar a coluna: grep -v nan entrada.csv > entrada_clean.csv
```

### Atividade 5.2 — SLAM

```bash
mkdir -p /tmp/slam_maps

# mapeamento
ros2 launch robotica_praticas atividade5_2.launch.py scenario:=none teleop:=true

# salvar mapa (em outro terminal, com o nó de SLAM rodando)
../tools/save_slam_map.sh /tmp/slam_maps/room

# localização (robô sequestrado)
# teleop:=true serve só para conferir a localização antes do sequestro.
# O sequestro é um teleporte: pause o Gazebo, selecione o modelo
# robotica_bot e use a ferramenta Translate (T), ou use:
#   gz model -m robotica_bot -x -2.5 -y -1.5 -z 0.05 -R 0 -P 0 -Y 1.57
ros2 launch robotica_praticas atividade5_2.launch.py \
  mode:=localization map_file:=/tmp/slam_maps/room scenario:=both teleop:=true

# após mover o robô (sequestro), publique uma pose inicial para relocalizar:
../tools/relocalize_slam.sh X Y YAW
# ou use o 2D Pose Estimate do RViz; --from-gazebo pega a pose do modelo
# no Gazebo (atalho de demonstração).
```

> O `slam_toolbox` em `mode:=localization` não faz relocalização global
> automática. Depois de um salto grande (robô sequestrado), use
> `/initialpose` (RViz 2D Pose Estimate ou `relocalize_slam.sh`) apontando
> para a nova posição, dentro da região mapeada, para recuperar a
> localização; sem isso o robô pode ficar perdido.

Cenários de SLAM disponíveis: `scenario:=none`, `lidar`, `odom`, `both`.

> O mapa só é salvo quando você chama `save_slam_map.sh`; o launch não
> salva automaticamente. Para comparar os cenários, salve cada um com um
> nome diferente (`room_lidar`, `room_odom`, `room_both`) antes de fechar
> a execução correspondente. Use `--map-only` para salvar só `.pgm/.yaml`:
> `../tools/save_slam_map.sh --map-only /tmp/slam_maps/room_lidar`.

---

## 5. PlotJuggler — dicas

Abra em um terminal que já tenha feito `source /opt/ros/humble/setup.bash`
e `source install/setup.bash`:

```bash
ros2 run plotjuggler plotjuggler
```

Se o gráfico ficar vazio com `time: 0.000`:

- na barra superior, use o ícone/menu **Streaming** (ondas de rádio),
  escolha **ROS2 Topic Subscriber** e clique no **Start** verde
  (atalho: **Ctrl+Space**);
- **“use header stamp”** é global no diálogo do ROS2 Topic Subscriber.
  Se estiver marcado e você selecionar `/cmd_vel` (Twist, sem header), o
  PlotJuggler usa timestamp 0 e o gráfico fica em `t=0.000`. Desmarque a
  opção ou use `/odom` / `/diff_drive_controller/cmd_vel_out`;
- para `/odom`, o “use header stamp” pode ficar marcado;
- conecte depois do Gazebo subir e use **Fit / Zoom to fit**;
- confira `ros2 topic hz /odom` (≈50 Hz).

Carregue os tópicos:

- Atividade 2: `/odom` (`twist.twist.linear.x`, `twist.twist.angular.z`) e
  `/cmd_vel`.
- Atividade 3/4/5.1: para ver a trajetória XY, use o plugin **XY Plot** e
  selecione `pose.pose.position.x` e `pose.pose.position.y` de:
  - `/groundtruth/odom` (real),
  - `/odometry/filtered` (EKF) ou `/odometry/sensor_fused` (Ativ. 4),
  - `/figure8/desired` (desejada).
- Atividade 4: `/imu/data` (orientation, angular_velocity,
  linear_acceleration), `/gps/fix` (latitude/longitude/altitude),
  `/gps/xyz`.
- Atividade 5.1: `/odom` (bruta), `/odom_noisy`, `/odometry/filtered`,
  `/groundtruth/odom`, `/figure8/desired`.
- Atividade 5.2: `/odom_used`, `/scan`, `/map`.

Os CSVs gerados pelo nó `figure8` também podem ser abertos no PlotJuggler
ou em Python (`/tmp/figure8*.csv`).

---

## 6. Limpeza de processos

Se o Gazebo reclamar de `Entity already exists` ou o launch travar, encerre
processos antigos:

```bash
pkill -9 -x gzserver
pkill -9 -x robot_state_pub
pkill -9 -x figure8
pkill -9 -x pose_controller
pkill -9 -x odom_tf_bridge
```

> O nome do processo do `robot_state_publisher` aparece truncado como
> `robot_state_pub` no Linux.

---

## 7. Estrutura

```
.
├── Atividade 1/ ... 5.2/        # PDF + roteiro.md + codigo/ (snapshot)
│   └── codigo/                  # workspace compilável da atividade
├── ros2_ws/                     # workspace canônico de desenvolvimento
│   ├── external_deps.sh         # FastDDS UDP + fallback local
│   ├── fastdds_udp.xml
│   └── src/
│       ├── model_description/   # Atividade 1: SDF + malhas COLLADA
│       │   ├── launch/gazebo.launch.py
│       │   ├── models/model_description/{model.sdf,meshes/*.dae}
│       │   └── worlds/empty.world
│       └── robotica_praticas/   # Atividades 2 a 5.2
│           ├── config/          # controladores, PID, EKF, SLAM, waypoints
│           ├── launch/          # bringup + um launch por atividade
│           ├── models/robot_base/ # SDF de referência
│           ├── robotica_praticas/ # nós Python
│           ├── rviz/            # configurações do RViz
│           ├── scripts/xacro_min.py # URDF em uma linha
│           ├── urdf/robot.urdf.xacro
│           └── worlds/          # empty.world e slam_room.world
└── tools/
    ├── save_slam_map.sh
    ├── relocalize_slam.sh      # /initialpose para o robô sequestrado (5.2)
    ├── make_robot_meshes.py     # gera as malhas COLLADA da Atividade 1
    ├── sweep_omega.sh           # varre Omega da trajetória em 8 (Ativ. 3)
    └── sync_activity_folders.sh # atualiza os snapshots das atividades
```
