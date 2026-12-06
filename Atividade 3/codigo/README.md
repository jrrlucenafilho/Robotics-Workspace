# Código da Atividade 3 — Controle de trajetória

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 3/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch robotica_praticas atividade3.launch.py demo:=figure8
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `config/pose_controller.yaml`
- `config/waypoints.yaml`
- `config/figure8.yaml`
- `robotica_praticas/pose_controller.py`
- `robotica_praticas/waypoint_follower.py`
- `robotica_praticas/figure8.py`
- `robotica_praticas/pid.py`
- `launch/atividade3.launch.py`
- `rviz/atividade3.rviz`
- `tools/sweep_omega.sh` (na pasta `codigo/tools`)

O roteiro de gravação está em `../roteiro.md`.
