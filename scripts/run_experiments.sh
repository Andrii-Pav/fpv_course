#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="results/T5${1:+_$1}"
cd "$ROOT" || exit 1
mkdir -p "$OUT"
rm -f "$OUT/experiments.csv"

for margin in 0.4 0.5 0.6; do
    echo "=== Політ з безпечним відступом $margin м ==="
    scripts/stop_sim.sh
    scripts/start_sim.sh
    if [ "$1" = "obstacle" ]; then
        scripts/spawn_obstacle.sh 0.8 2.0
    fi
    scripts/run_mission.sh safety_margin:=$margin run_label:=margin_$margin \
        results_file:=$OUT/experiments.csv
    python3 scripts/plot_run.py margin_$margin --dir "$OUT"
done

scripts/stop_sim.sh
python3 scripts/plot_experiments.py "$OUT/experiments.csv"
