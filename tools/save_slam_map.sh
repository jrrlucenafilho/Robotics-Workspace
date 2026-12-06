#!/usr/bin/env bash
# Salva o mapa do slam_toolbox.
#
# Uso:
#   ./tools/save_slam_map.sh [--map-only] /tmp/slam_maps/room
#
# --map-only salva apenas o .pgm/.yaml (rapido; suficiente para comparar
# os cenarios). Sem a opcao, tambem serializa .posegraph/.data, necessario
# para rodar em mode:=localization.
#
# O no de SLAM precisa estar rodando em mode:=mapping. Em mode:=localization
# o servico save_map nao existe; o script avisa depois do timeout.
set -uo pipefail

put_usage() {
  cat <<'EOF'
Uso:
  save_slam_map.sh [--map-only] /tmp/slam_maps/room

Opcoes:
  --map-only   salva apenas .pgm/.yaml (nao gera posegraph)
  -h, --help   mostra esta ajuda

Variaveis opcionais:
  SAVE_TIMEOUT=30        timeout do save_map (s)
  SERIALIZE_TIMEOUT=60   timeout do serialize_map (s)
EOF
}

MAP_ONLY=false
if [ "${1:-}" = "--map-only" ]; then
  MAP_ONLY=true
  shift
elif [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
  put_usage
  exit 0
fi

NAME="${1:-/tmp/slam_maps/room}"
mkdir -p "$(dirname "$NAME")"

SAVE_TIMEOUT="${SAVE_TIMEOUT:-30}"
SERIALIZE_TIMEOUT="${SERIALIZE_TIMEOUT:-60}"

echo "Salvando mapa em ${NAME}.pgm/.yaml ..."
if ! timeout "$SAVE_TIMEOUT" ros2 service call /slam_toolbox/save_map \
    slam_toolbox/srv/SaveMap "{name: {data: '${NAME}'}}"; then
  echo "Erro: /slam_toolbox/save_map nao respondeu em ${SAVE_TIMEOUT}s." >&2
  echo "Verifique se o launch esta rodando em mode:=mapping (nao localization)" >&2
  echo "e se o ambiente ROS foi carregado neste terminal." >&2
  exit 1
fi

if [ "$MAP_ONLY" = false ]; then
  echo "Salvando posegraph serializado em ${NAME}.posegraph ..."
  if ! timeout "$SERIALIZE_TIMEOUT" ros2 service call /slam_toolbox/serialize_map \
      slam_toolbox/srv/SerializePoseGraph "{filename: '${NAME}'}"; then
    echo "Erro: /slam_toolbox/serialize_map nao respondeu em ${SERIALIZE_TIMEOUT}s." >&2
    echo "O .pgm/.yaml ja foi salvo. Para comparar mapas, use --map-only;" >&2
    echo "para o modo localization, aumente SERIALIZE_TIMEOUT e tente de novo." >&2
    exit 1
  fi
fi

echo "Arquivos gerados:"
ls -l "${NAME}.pgm" "${NAME}.yaml" 2>/dev/null || true
if [ "$MAP_ONLY" = false ]; then
  ls -l "${NAME}.posegraph" "${NAME}.data" 2>/dev/null || true
fi
