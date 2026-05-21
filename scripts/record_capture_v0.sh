#!/usr/bin/env bash
set -euo pipefail

usage() {
  printf '%s\n' \
    "Usage: $0 [--topics FILE] [--output-root DIR] [--run-id NAME] [--duration SEC]" \
    "" \
    "Records Capture Hardware v0 topics with ros2 bag record." \
    "" \
    "Defaults:" \
    "  --topics      configs/capture_topics_v0.txt" \
    "  --output-root bags" \
    "  --run-id      UTC timestamp + hostname"
}

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
topics_file="$repo_root/configs/capture_topics_v0.txt"
output_root="$repo_root/bags"
run_id="$(date -u +%Y%m%dT%H%M%SZ)-$(hostname -s)"
duration=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --topics)
      topics_file="$2"
      shift 2
      ;;
    --output-root)
      output_root="$2"
      shift 2
      ;;
    --run-id)
      run_id="$2"
      shift 2
      ;;
    --duration)
      duration="$2"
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

if ! command -v ros2 >/dev/null 2>&1; then
  printf 'error: ros2 command not found. Source the ROS 2 environment first.\n' >&2
  exit 1
fi

if [[ ! -f "$topics_file" ]]; then
  printf 'error: topics file does not exist: %s\n' "$topics_file" >&2
  exit 1
fi

mapfile -t topics < <(sed -e 's/[[:space:]]*#.*$//' -e '/^[[:space:]]*$/d' "$topics_file")

if [[ "${#topics[@]}" -eq 0 ]]; then
  printf 'error: no topics found in %s\n' "$topics_file" >&2
  exit 1
fi

output_path="$output_root/$run_id"

if [[ -e "$output_path" ]]; then
  printf 'error: output path already exists: %s\n' "$output_path" >&2
  exit 1
fi

mkdir -p "$output_root"

manifest_path="$output_root/$run_id.capture_manifest.txt"
{
  printf 'run_id: %s\n' "$run_id"
  printf 'created_utc: %s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  printf 'hostname: %s\n' "$(hostname)"
  printf 'user: %s\n' "${USER:-unknown}"
  printf 'repo_root: %s\n' "$repo_root"
  printf 'topics_file: %s\n' "$topics_file"
  printf 'output_path: %s\n' "$output_path"
  printf 'duration_sec: %s\n' "${duration:-manual}"
  printf 'ros2_version:\n'
  ros2 --version 2>&1 | sed 's/^/  /' || true
  printf 'topics:\n'
  printf '  - %s\n' "${topics[@]}"
} > "$manifest_path"

printf 'Recording %s topics to %s\n' "${#topics[@]}" "$output_path"
printf 'Manifest: %s\n' "$manifest_path"
printf 'Stop with Ctrl-C if no --duration was provided.\n'

record_cmd=(ros2 bag record --storage sqlite3 -o "$output_path" "${topics[@]}")

if [[ -n "$duration" ]]; then
  timeout --signal=SIGINT "$duration" "${record_cmd[@]}"
else
  "${record_cmd[@]}"
fi

printf '\nRecording finished.\n'
printf 'Run timing audit:\n'
printf '  python3 scripts/audit_rosbag_timing.py %q \\\n' "$output_path"
printf '    --json benchmarks/runs/%q/metrics.json \\\n' "$run_id"
printf '    --csv benchmarks/runs/%q/timing.csv\n' "$run_id"
