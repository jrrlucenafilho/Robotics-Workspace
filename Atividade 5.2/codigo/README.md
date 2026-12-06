# Código da Atividade 5.2 — SLAM

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 5.2/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch robotica_praticas atividade5_2.launch.py scenario:=none teleop:=true
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `config/slam_toolbox_mapping.yaml`
- `config/slam_toolbox_localization.yaml`
- `config/controllers.yaml`
- `robotica_praticas/odom_tf_bridge.py`
- `launch/atividade5_2.launch.py`
- `worlds/slam_room.world`
- `rviz/slam.rviz`
- `tools/save_slam_map.sh` (na pasta `codigo/tools`)
- `tools/relocalize_slam.sh` (na pasta `codigo/tools`)

> No modo `localization`, o `slam_toolbox` não relocaliza sozinho após um
> salto grande. Depois de mover o robô, use o **2D Pose Estimate** do RViz
> ou `../tools/relocalize_slam.sh X Y YAW` (ou `--from-gazebo`). A partir
> da raiz do repositório, o caminho é `./tools/relocalize_slam.sh`.

O roteiro de gravação está em `../roteiro.md`.
