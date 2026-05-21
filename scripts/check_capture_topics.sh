#!/usr/bin/env bash
set -euo pipefail

usage() {
  printf '%s\n' \
    "Usage: $0 [--topics FILE]" \
    "" \
    "Checks whether Capture Hardware v0 topics are visible in ROS 2."
}

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
topics_file="$repo_root/configs/capture_topics_v0.txt"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --topics)
      topics_file="$2"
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

mapfile -t expected_topics < <(
  sed -e 's/[[:space:]]*#.*$//' -e '/^[[:space:]]*$/d' "$topics_file" | sort -u
)
mapfile -t active_topics < <(ros2 topic list | sort -u)

missing=0

printf 'Capture topic preflight\n'
printf 'topics file: %s\n\n' "$topics_file"

for topic in "${expected_topics[@]}"; do
  found=0
  for active in "${active_topics[@]}"; do
    if [[ "$topic" == "$active" ]]; then
      found=1
      break
    fi
  done

  if [[ "$found" -eq 1 ]]; then
    printf '[ok]      %s\n' "$topic"
  else
    printf '[missing] %s\n' "$topic"
    missing=$((missing + 1))
  fi
done

printf '\nexpected: %s\n' "${#expected_topics[@]}"
printf 'active:   %s\n' "${#active_topics[@]}"
printf 'missing:  %s\n' "$missing"

if [[ "$missing" -gt 0 ]]; then
  exit 1
fi

