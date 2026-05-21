#!/usr/bin/env bash
set -euo pipefail

usage() {
  printf '%s\n' \
    "Usage: $0 [--run-id NAME] [--duration SEC] [--jitter-ms MS] [--drop-probability P]" \
    "" \
    "Creates a synthetic timing bag and runs the LocaBox timing audit."
}

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
run_id="synthetic-$(date -u +%Y%m%dT%H%M%SZ)"
duration="30"
jitter_ms="0.5"
drop_probability="0.0"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --run-id)
      run_id="$2"
      shift 2
      ;;
    --duration)
      duration="$2"
      shift 2
      ;;
    --jitter-ms)
      jitter_ms="$2"
      shift 2
      ;;
    --drop-probability)
      drop_probability="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'error: unknown argument: %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

bag_path="$repo_root/bags/$run_id"
run_path="$repo_root/benchmarks/runs/$run_id"

python3 "$repo_root/scripts/create_synthetic_rosbag2.py" "$bag_path" \
  --duration "$duration" \
  --jitter-ms "$jitter_ms" \
  --drop-probability "$drop_probability" \
  --force

python3 "$repo_root/scripts/audit_rosbag_timing.py" "$bag_path" \
  --max-gap-ms 250 \
  --json "$run_path/metrics.json" \
  --csv "$run_path/timing.csv"

cat > "$run_path/report.md" <<EOF
# No-hardware dry run: $run_id

This run used a synthetic rosbag2-like SQLite bag. Message payloads are empty.

## Inputs

- Bag: $bag_path
- Duration: $duration seconds
- Jitter: $jitter_ms ms
- Drop probability: $drop_probability

## Outputs

- Metrics: $run_path/metrics.json
- Timing CSV: $run_path/timing.csv

## Interpretation

This validates repository tooling only. It does not validate sensor drivers,
timestamp provenance, localization, mapping, or field robustness.
EOF

printf '\nDry run artifacts:\n'
printf '  bag:    %s\n' "$bag_path"
printf '  report: %s\n' "$run_path/report.md"

