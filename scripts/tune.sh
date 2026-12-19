#!/bin/sh
# Continuous carrier on GPIO4.  Usage: tune.sh [freq_hz]
set -e
cd "$(dirname "$0")/.."
exec ./rp1tx vfo -f "${1:-7100000}"
