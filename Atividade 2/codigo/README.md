# Código da Atividade 2 — Controle de velocidade

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 2/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch robotica_praticas atividade2.launch.py
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `urdf/robot.urdf.xacro`
- `models/robot_base/`
- `config/controllers.yaml`
- `launch/bringup.launch.py`
- `launch/atividade2.launch.py`
- `worlds/empty.world`

O roteiro de gravação está em `../roteiro.md`.
