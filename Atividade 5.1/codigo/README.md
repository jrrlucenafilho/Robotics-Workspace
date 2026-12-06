# Código da Atividade 5.1 — Estimação de estados

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo `ros2_ws/` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

```bash
./tools/sync_activity_folders.sh
```

## Como compilar e rodar

A partir da raiz do repositório:

```bash
cd "Atividade 5.1/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
ros2 launch robotica_praticas atividade5_1.launch.py
```

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

- `config/ekf.yaml`
- `config/figure8.yaml`
- `robotica_praticas/figure8.py`
- `robotica_praticas/odom_tf_bridge.py`
- `robotica_praticas/state_csv_logger.py`
- `launch/atividade5_1.launch.py`
- `rviz/atividade5_1.rviz`
- CSV de exemplo: `../atividade5_1_estados.csv`

O roteiro de gravação está em `../roteiro.md`.
