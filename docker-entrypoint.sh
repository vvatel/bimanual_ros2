#!/bin/bash
set -e
source /ws/env.sh
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  echo "biman: network interface '$BIMAN_DDS_IFACE' not found; Cyclone DDS will choose one itself" \
       "(set DDS_IFACE to override)." >&2
fi
exec "$@"
