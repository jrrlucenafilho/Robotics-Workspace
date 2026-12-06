# Código da Atividade 1 — ROS 2 e Gazebo

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 1/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch model_description gazebo.launch.py
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `models/model_description/model.sdf`
- `models/model_description/model.config`
- `models/model_description/meshes/*.dae`
- `launch/gazebo.launch.py`
- `worlds/empty.world`
- `tools/make_robot_meshes.py` (na pasta `codigo/tools`)

O roteiro de gravação está em `../roteiro.md`.
