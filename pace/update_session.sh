#!/usr/bin/env bash
# Compatibility entry point for the former standalone updater.
set -euo pipefail
exec bash "$(dirname "$(realpath "$0")")/install.sh" --offline
