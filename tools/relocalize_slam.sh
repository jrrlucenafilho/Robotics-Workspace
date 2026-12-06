#!/usr/bin/env bash
# Publica uma pose inicial (/initialpose) para o slam_toolbox em modo
# localization. Use depois de mover o robô (robô sequestrado) para que
# o scan matching volte a se alinhar ao mapa.
#
# Uso:
#   ./tools/relocalize_slam.sh X Y YAW
#   ./tools/relocalize_slam.sh --from-gazebo [ENTIDADE]
#
# X, Y em metros e YAW em radianos, no frame do mapa.
#
# --from-gazebo lê a pose atual do modelo no Gazebo. É um atalho de
# demonstração: no exercício, prefira o 2D Pose Estimate do RViz ou
# informe a pose estimada manualmente. A odometria do SLAM continua
# sendo relativa; isso apenas fornece a pose inicial da localização.
set -euo pipefail
export LC_ALL=C

usage() {
  cat <<'EOF'
Uso:
  relocalize_slam.sh X Y YAW
  relocalize_slam.sh --from-gazebo [ENTIDADE]

X, Y em metros; YAW em radianos; ENTIDADE padrão: robotica_bot.
Exemplos:
  ./tools/relocalize_slam.sh -2.5 -1.0 1.57
  ./tools/relocalize_slam.sh --from-gazebo
EOF
}

if [ "${1:-}" = "--from-gazebo" ]; then
  ENTITY="${2:-robotica_bot}"
  if ! POSE="$(gz model -m "$ENTITY" -p 2>/dev/null)"; then
    echo "Erro: não foi possível ler a pose de '$ENTITY' no Gazebo." >&2
    echo "Verifique se a simulação está rodando." >&2
    exit 1
  fi
  # Saída do gz: x y z roll pitch yaw
  read -r X Y Z ROLL PITCH YAW <<< "$POSE"
  echo "Pose do Gazebo (${ENTITY}): x=${X} y=${Y} yaw=${YAW} rad"
elif [ "$#" -eq 3 ]; then
  X="$1"
  Y="$2"
  YAW="$3"
elif [ "$#" -eq 0 ] || [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  usage
  exit 0
else
  usage >&2
  exit 1
fi

for value in "$X" "$Y" "$YAW"; do
  if ! [[ "$value" =~ ^[-+]?[0-9]*\.?[0-9]+([eE][-+]?[0-9]+)?$ ]]; then
    echo "Erro: valor numérico inválido: '$value'" >&2
    exit 1
  fi
done

read -r QZ QW < <(python3 - "$YAW" <<'PY'
import math
import sys

yaw = float(sys.argv[1])
print(f"{math.sin(yaw / 2.0):.9f} {math.cos(yaw / 2.0):.9f}")
PY
)

echo "Publicando /initialpose: x=${X} y=${Y} yaw=${YAW} rad"
if ! timeout 10 ros2 topic pub --once --spin-time 2.0 /initialpose \
  geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: 'map'}, pose: {pose: {position: {x: ${X}, y: ${Y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${QZ}, w: ${QW}}}}}"; then
  echo "Erro: /initialpose não foi entregue. O nó de localização está rodando?" >&2
  exit 1
fi

echo "Aguarde 1-2 s e confira o alinhamento do /scan no RViz e a TF map -> odom."
