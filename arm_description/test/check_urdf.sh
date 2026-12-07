#!/usr/bin/env bash
# Usage: check_urdf.sh <file.urdf.xacro>
# Expands the xacro into a temporary URDF and validates it with check_urdf.
set -euo pipefail

tmp_urdf="$(mktemp --suffix=.urdf)"
trap 'rm -f "${tmp_urdf}"' EXIT

xacro "$1" > "${tmp_urdf}"
check_urdf "${tmp_urdf}"
