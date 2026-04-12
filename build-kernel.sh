#!/usr/bin/env bash
set -euo pipefail

export ARCH="${ARCH:-arm64}"
export CROSS_COMPILE="${CROSS_COMPILE:-aarch64-unknown-linux-gnu-}"

exec make "$@"
