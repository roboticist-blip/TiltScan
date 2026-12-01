#!/bin/bash

set -e

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source "$HOME/miniforge3/etc/profile.d/conda.sh"
conda activate tiltscan

cd "$PROJECT_DIR"

echo "================================"
echo "        TiltScan v2.0"
echo "================================"
echo "Python: $(python --version)"
echo "Architecture: $(uname -m)"
echo "Environment: $CONDA_DEFAULT_ENV"
echo "================================"

exec python -m tiltscan.record --config config.yaml
