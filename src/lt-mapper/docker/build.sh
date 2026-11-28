#!/usr/bin/env bash
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
docker build -f "$script_dir/Dockerfile" -t lt-mapper:humble "$script_dir/.."
