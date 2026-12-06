#!/usr/bin/env bash
# Varre o Omega da trajetória em 8 e encontra o maior valor que o robô
# ainda segue dentro dos limites de RMSE.
#
# Uso (a partir da raiz do repositório ou do snapshot da Atividade 3):
#   ./tools/sweep_omega.sh
#   ./tools/sweep_omega.sh /tmp/sweep_omega.csv
#
# Variáveis opcionais:
#   OMEGA_START=0.3 OMEGA_END=1.2 OMEGA_STEP=0.1
#   FIGURE8_MODE=feedforward
#   PERIODS=1.0
#   POS_LIMIT=0.30 THETA_LIMIT=0.40
#   RUN_TIMEOUT=90
#
# Observação: cada rodada sobe e fecha um Gazebo. Rode sem outra sessão
# importante do Gazebo aberta.
set -o pipefail
# Força ponto decimal (evita "0,60" em locales pt_BR).
export LC_ALL=C

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
OUT="${1:-$ROOT/sweep_omega.csv}"
START="${OMEGA_START:-0.3}"
END="${OMEGA_END:-1.2}"
STEP="${OMEGA_STEP:-0.1}"
MODE="${FIGURE8_MODE:-feedforward}"
PERIODS="${PERIODS:-1.0}"
POS_LIMIT="${POS_LIMIT:-0.30}"
THETA_LIMIT="${THETA_LIMIT:-0.40}"
RUN_TIMEOUT="${RUN_TIMEOUT:-90}"

source /opt/ros/humble/setup.bash
if [ -f "$WS/external_deps.sh" ]; then
  source "$WS/external_deps.sh" >/dev/null
fi
if [ ! -f "$WS/install/setup.bash" ]; then
  echo "Compile o workspace primeiro:"
  echo "  cd $WS && source /opt/ros/humble/setup.bash && colcon build --symlink-install"
  exit 1
fi
source "$WS/install/setup.bash"

mkdir -p "$(dirname "$OUT")"
printf 'omega,rmse_pos,rmse_theta,status\n' > "$OUT"

omega="$START"
best=""
n=0

while awk -v w="$omega" -v e="$END" 'BEGIN{exit !(w <= e)}'; do
  n=$((n + 1))
  port=$((11500 + n))
  log="/tmp/figure8_sweep_${n}_${omega}.log"
  csv="/tmp/figure8_sweep_${n}_${omega}.csv"
  export GAZEBO_MASTER_URI="http://127.0.0.1:${port}"

  echo "[$n] omega=$omega modo=$MODE periodos=$PERIODS"
  setsid ros2 launch robotica_praticas atividade3.launch.py \
    demo:=figure8 gui:=false rviz:=false \
    figure8_mode:="$MODE" omega:="$omega" periods:="$PERIODS" \
    csv_path:="$csv" > "$log" 2>&1 &
  pid=$!

  found=0
  for _ in $(seq 1 "$RUN_TIMEOUT"); do
    if grep -q 'FIM | RMSE' "$log" 2>/dev/null; then
      found=1
      break
    fi
    if ! kill -0 "$pid" 2>/dev/null; then
      break
    fi
    sleep 1
  done

  if [ "$found" = 1 ]; then
    pos=$(grep -oP 'RMSE posicao = \K[0-9.]+' "$log" | tail -1)
    th=$(grep -oP 'RMSE theta = \K[0-9.]+' "$log" | tail -1)
    if awk -v p="$pos" -v t="$th" -v pl="$POS_LIMIT" -v tl="$THETA_LIMIT" \
        'BEGIN{exit !(p <= pl && t <= tl)}'; then
      status=ok
      best="$omega"
    else
      status=fail
    fi
    printf '%s,%s,%s,%s\n' "$omega" "$pos" "$th" "$status" >> "$OUT"
    echo "    RMSE pos=$pos m | theta=$th rad -> $status"
  else
    printf '%s,,,timeout\n' "$omega" >> "$OUT"
    echo "    timeout (veja $log)"
  fi

  kill -INT -"$pid" 2>/dev/null || kill -INT "$pid" 2>/dev/null || true
  sleep 3
  kill -9 -"$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true

  # Fallback: não deixa Gazebo/nós órfãos da rodada.
  pkill -9 -x gzserver 2>/dev/null || true
  pkill -9 -x robot_state_pub 2>/dev/null || true
  for node in figure8 odom_tf_bridge cmd_vel_relay imu_noise \
              scan_to_points gps_to_xyz; do
    pkill -9 -x "$node" 2>/dev/null || true
  done
  sleep 1

  omega=$(awk -v w="$omega" -v s="$STEP" 'BEGIN{printf "%.2f", w + s}')
done

echo
echo "Resultados salvos em: $OUT"
if [ -n "$best" ]; then
  echo "Maior Omega aprovado: $best"
else
  echo "Nenhum Omega passou nos limites."
fi
echo "Critério: RMSE pos <= $POS_LIMIT m e RMSE theta <= $THETA_LIMIT rad"
