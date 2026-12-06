#!/usr/bin/env bash
# Ambiente auxiliar do workspace.
#
# Se as dependencias estiverem instaladas via apt em /opt/ros/humble, este
# script so configura o perfil FastDDS (UDP) para evitar erros de shared
# memory. Caso contrario, usa o prefixo local ~/.local/ros2_extra.
#
# Use: source ros2_ws/external_deps.sh
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Evita problemas de shared memory do FastDDS em ambientes com muitos
# processos/restarts (erros "open_and_lock_file failed").
if [ -f "${SCRIPT_DIR}/fastdds_udp.xml" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="${SCRIPT_DIR}/fastdds_udp.xml"
fi

if [ -d "/opt/ros/humble/share/robot_localization" ] && \
   [ -d "/opt/ros/humble/share/slam_toolbox" ]; then
  echo "[external_deps] usando os pacotes do sistema em /opt/ros/humble"
  return 0 2>/dev/null || exit 0
fi

EXTRA_PREFIX="${HOME}/.local/ros2_extra/opt/ros/humble"
if [ -d "${EXTRA_PREFIX}" ]; then
  export AMENT_PREFIX_PATH="${EXTRA_PREFIX}:${AMENT_PREFIX_PATH}"
  export CMAKE_PREFIX_PATH="${EXTRA_PREFIX}:${CMAKE_PREFIX_PATH}"
  export LD_LIBRARY_PATH="${EXTRA_PREFIX}/lib:${HOME}/.local/ros2_extra/usr/lib/x86_64-linux-gnu:${HOME}/.local/ros2_extra/usr/lib:${LD_LIBRARY_PATH}"
  export PYTHONPATH="${EXTRA_PREFIX}/local/lib/python3.10/dist-packages:${EXTRA_PREFIX}/lib/python3.10/site-packages:${PYTHONPATH}"
  export PATH="${EXTRA_PREFIX}/bin:${PATH}"
  echo "[external_deps] usando o prefixo local ${EXTRA_PREFIX}"
else
  echo "[external_deps] robot_localization/slam_toolbox nao encontrados."
  echo "[external_deps] As Atividades 1-4 seguem funcionando; instale esses"
  echo "[external_deps] pacotes via apt para rodar as Atividades 5.1 e 5.2."
fi
