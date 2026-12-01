#!/usr/bin/env bash
# Ejecutar en la sesión gráfica de Ubuntu con el workspace compilado.
set -euo pipefail
n=${1:-3}
seed=${2:-42}
out="$(pwd)/evidencia/$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$out"
bag_pid='' graph_pid='' launch_pid=''
finish() {
  for pid in "$bag_pid" "$graph_pid" "$launch_pid"; do
    if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi
  done
  for pid in "$bag_pid" "$launch_pid"; do
    if [[ -n "$pid" ]]; then wait "$pid" || true; fi
  done
}
trap finish EXIT
trap 'exit 130' INT TERM
ros2 bag record -o "$out/bag" /clock /tf /tf_static /joint_states /camara/info /camara/imagen /poses /piezas /estado /estado_visual /acople/orden /acople/estado >"$out/bag.log" 2>&1 &
bag_pid=$!
ros2 launch cucei_bringup celda.launch.py cantidad:="$n" semilla:="$seed" salida:="$out" >"$out/launch.log" 2>&1 &
launch_pid=$!
ros2 run rqt_graph rqt_graph >"$out/rqt.log" 2>&1 &
graph_pid=$!
echo "Corrida en $out"
timeout=${CUCEI_TIMEOUT_S:-900}
for ((i=0;i<timeout;i++)); do
  if [[ -z ${shot:-} ]] && ros2 node list 2>/dev/null | grep -qx /gestor; then
    win=$(xdotool search --onlyvisible --name 'rqt_graph|Node Graph' 2>/dev/null | tail -1 || true)
    if [[ -n "$win" ]]; then
      if import -window "$win" "$out/rqt_graph.png"; then shot=yes; fi
    fi
  fi
  if [[ -s "$out/resultado.json" ]]; then break; fi
  kill -0 "$launch_pid" 2>/dev/null || break
  sleep 1
done
test -s "$out/resultado.json" || { echo 'Sin resultado. Consultar launch.log'; exit 1; }
cat "$out/resultado.json"

# Una corrida incompleta no debe reportarse como exitosa en la terminal.
python3 - "$out/resultado.json" <<'PY_RESULT'
import json, sys
with open(sys.argv[1]) as f: r=json.load(f)
sys.exit(0 if r['completa'] and r['confirmadas']==r['esperadas'] else 2)
PY_RESULT
