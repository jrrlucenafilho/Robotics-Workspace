# model_description — Atividade 1

Pacote ROS 2 da Atividade 1. Ele descreve o robô diferencial em **SDF** e
usa **malhas COLLADA (`.dae`)** no visual.

## Conteúdo

```text
model_description/
├── launch/gazebo.launch.py
├── models/model_description/
│   ├── model.config
│   ├── model.sdf
│   └── meshes/
│       ├── chassis.dae
│       ├── wheel.dae
│       ├── caster.dae
│       ├── lidar.dae
│       ├── camera.dae
│       ├── imu.dae
│       └── gps.dae
└── worlds/empty.world
```

- `model.sdf`: links, juntas, colisões primitivas, visuais em malha e o
  plugin `libgazebo_ros_diff_drive.so`.
- `meshes/*.dae`: malhas com material próprio, geradas por
  `tools/make_robot_meshes.py`.
- `launch/gazebo.launch.py`: configura `GAZEBO_MODEL_PATH`, sobe o Gazebo
  Classic, carrega o mundo e faz o spawn do modelo.

Os sensores estão **apenas visuais** nesta etapa; os plugins de sensor são
adicionados na Atividade 4. A conversão para URDF + `ros2_control` é feita
na Atividade 2.

## Compilar e rodar

A partir da raiz do workspace (`ros2_ws`):

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch model_description gazebo.launch.py
```

Opcionalmente, abra o teleop em outro terminal:

```bash
ros2 launch model_description gazebo.launch.py teleop:=true
```

ou:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Tópicos do plugin de tração

- Comando: `/cmd_vel` (`geometry_msgs/Twist`)
- Odometria: `/odom`
- TF: `odom → base_link`

## Regenerar as malhas

As malhas são geradas por um script Python sem dependências externas:

```bash
python3 tools/make_robot_meshes.py
```

O script escreve em
`ros2_ws/src/model_description/models/model_description/meshes/`.
