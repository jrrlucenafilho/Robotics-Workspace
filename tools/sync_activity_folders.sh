#!/usr/bin/env bash
# Gera snapshots compiláveis do workspace dentro de cada pasta de atividade.
#
# Uso: ./tools/sync_activity_folders.sh
#
# A fonte canônica continua sendo ros2_ws/. As pastas Atividade X/codigo/
# são cópias completas (sem build/install/log) para consulta e entrega.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SRC="$ROOT/ros2_ws"

for act in "1" "2" "3" "4" "5.1" "5.2"; do
  dir="$ROOT/Atividade $act/codigo"
  dest="$dir/ros2_ws"
  echo "Sincronizando Atividade $act -> $dir"
  mkdir -p "$dest"
  if [ "$act" = "1" ]; then
    # A Atividade 1 tem um pacote proprio (model_description), sem os
    # pacotes das atividades seguintes.
    mkdir -p "$dest/src"
    rsync -a --delete --delete-excluded --exclude '__pycache__' \
      "$SRC/src/model_description/" "$dest/src/model_description/"
    cp "$SRC/external_deps.sh" "$dest/"
    cp "$SRC/fastdds_udp.xml" "$dest/"
    mkdir -p "$dir/tools"
    cp "$ROOT/tools/make_robot_meshes.py" "$dir/tools/"
  elif [ "$act" = "3" ]; then
    rsync -a --delete --delete-excluded \
      --exclude build --exclude install --exclude log --exclude '__pycache__' \
      "$SRC/" "$dest/"
    mkdir -p "$dir/tools"
    cp "$ROOT/tools/sweep_omega.sh" "$dir/tools/"
    chmod +x "$dir/tools/sweep_omega.sh"
  else
    rsync -a --delete --delete-excluded \
      --exclude build --exclude install --exclude log --exclude '__pycache__' \
      "$SRC/" "$dest/"
  fi

  case "$act" in
    1)
      title="Atividade 1 — ROS 2 e Gazebo"
      run="ros2 launch model_description gazebo.launch.py"
      files="- \`models/model_description/model.sdf\`\n- \`models/model_description/model.config\`\n- \`models/model_description/meshes/*.dae\`\n- \`launch/gazebo.launch.py\`\n- \`worlds/empty.world\`\n- \`tools/make_robot_meshes.py\` (na pasta \`codigo/tools\`)"
      ;;
    2)
      title="Atividade 2 — Controle de velocidade"
      run="ros2 launch robotica_praticas atividade2.launch.py"
      files="- \`urdf/robot.urdf.xacro\`\n- \`models/robot_base/\`\n- \`config/controllers.yaml\`\n- \`launch/bringup.launch.py\`\n- \`launch/atividade2.launch.py\`\n- \`worlds/empty.world\`"
      ;;
    3)
      title="Atividade 3 — Controle de trajetória"
      run="ros2 launch robotica_praticas atividade3.launch.py demo:=figure8"
      files="- \`config/pose_controller.yaml\`\n- \`config/waypoints.yaml\`\n- \`config/figure8.yaml\`\n- \`robotica_praticas/pose_controller.py\`\n- \`robotica_praticas/waypoint_follower.py\`\n- \`robotica_praticas/figure8.py\`\n- \`robotica_praticas/pid.py\`\n- \`launch/atividade3.launch.py\`\n- \`rviz/atividade3.rviz\`\n- \`tools/sweep_omega.sh\` (na pasta \`codigo/tools\`)"
      ;;
    4)
      title="Atividade 4 — Sensores"
      run="ros2 launch robotica_praticas atividade4.launch.py"
      files="- \`urdf/robot.urdf.xacro\` (IMU, GPS, câmera, lidar)\n- \`config/figure8.yaml\`\n- \`robotica_praticas/sensor_pose.py\`\n- \`robotica_praticas/sensor_csv_logger.py\`\n- \`robotica_praticas/imu_noise.py\`\n- \`robotica_praticas/gps_to_xyz.py\`\n- \`robotica_praticas/scan_to_points.py\`\n- \`robotica_praticas/figure8.py\`\n- \`launch/atividade4.launch.py\`\n- \`rviz/atividade4.rviz\`\n- \`worlds/slam_room.world\`"
      ;;
    5.1)
      title="Atividade 5.1 — Estimação de estados"
      run="ros2 launch robotica_praticas atividade5_1.launch.py"
      files="- \`config/ekf.yaml\`\n- \`config/figure8.yaml\`\n- \`robotica_praticas/figure8.py\`\n- \`robotica_praticas/odom_tf_bridge.py\`\n- \`robotica_praticas/state_csv_logger.py\`\n- \`launch/atividade5_1.launch.py\`\n- \`rviz/atividade5_1.rviz\`\n- CSV de exemplo: \`../atividade5_1_estados.csv\`"
      ;;
    5.2)
      title="Atividade 5.2 — SLAM"
      run="ros2 launch robotica_praticas atividade5_2.launch.py scenario:=none teleop:=true"
      files="- \`config/slam_toolbox_mapping.yaml\`\n- \`config/slam_toolbox_localization.yaml\`\n- \`config/controllers.yaml\`\n- \`robotica_praticas/odom_tf_bridge.py\`\n- \`launch/atividade5_2.launch.py\`\n- \`worlds/slam_room.world\`\n- \`rviz/slam.rviz\`\n- \`tools/save_slam_map.sh\` (na pasta \`codigo/tools\`)\n- \`tools/relocalize_slam.sh\` (na pasta \`codigo/tools\`)"
      ;;
  esac

  cat > "$dir/README.md" <<EOF
# Código da ${title}

Esta pasta é um **snapshot compilável** do workspace ROS 2 no estado atual.
A fonte canônica de desenvolvimento continua sendo \`ros2_ws/\` na raiz do
repositório. Para atualizar os snapshots depois de mexer no código central:

\`\`\`bash
./tools/sync_activity_folders.sh
\`\`\`

## Como compilar e rodar

A partir da raiz do repositório:

\`\`\`bash
cd "Atividade ${act}/codigo/ros2_ws"
source /opt/ros/humble/setup.bash
source external_deps.sh   # opcional (FastDDS/fallback)
colcon build --symlink-install
source install/setup.bash
${run}
\`\`\`

## Arquivos principais desta atividade

O snapshot inclui o pacote completo; a lista abaixo destaca os arquivos
específicos desta prática.

${files}

O roteiro de gravação está em \`../ROTEIRO.md\`.
EOF
  # As listas acima usam \n para caber no case; aqui viram quebras reais.
  sed -i 's/\\n/\n/g' "$dir/README.md"

  if [ "$act" = "5.2" ]; then
    cat >> "$dir/README.md" <<'EOF'

> No modo `localization`, o `slam_toolbox` não relocaliza sozinho após um
> salto grande. Depois de mover o robô, use o **2D Pose Estimate** do RViz
> ou `../tools/relocalize_slam.sh X Y YAW` (ou `--from-gazebo`). A partir
> da raiz do repositório, o caminho é `./tools/relocalize_slam.sh`.
EOF
  fi
done

# O script de mapa fica fora do workspace, então copiamos para o snapshot
# da Atividade 5.2 para que o roteiro funcione também dentro de codigo/.
mkdir -p "$ROOT/Atividade 5.2/codigo/tools"
cp "$ROOT/tools/save_slam_map.sh" "$ROOT/Atividade 5.2/codigo/tools/"
cp "$ROOT/tools/relocalize_slam.sh" "$ROOT/Atividade 5.2/codigo/tools/"
chmod +x "$ROOT/Atividade 5.2/codigo/tools/save_slam_map.sh"
chmod +x "$ROOT/Atividade 5.2/codigo/tools/relocalize_slam.sh"

echo "Pronto."
