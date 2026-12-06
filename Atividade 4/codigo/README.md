# Código da Atividade 4 — Sensores

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 4/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch robotica_praticas atividade4.launch.py
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `urdf/robot.urdf.xacro` (IMU, GPS, câmera, lidar)
- `config/figure8.yaml`
- `robotica_praticas/sensor_pose.py`
- `robotica_praticas/sensor_csv_logger.py`
- `robotica_praticas/imu_noise.py`
- `robotica_praticas/gps_to_xyz.py`
- `robotica_praticas/scan_to_points.py`
- `robotica_praticas/figure8.py`
- `launch/atividade4.launch.py`
- `rviz/atividade4.rviz`
- `worlds/slam_room.world`

O roteiro de gravação está em `../roteiro.md`.
