#!/bin/bash
# Run the website tool tests inside the maze-sim distrobox (it has pytest, numpy and opencv).
cd "$(dirname "$0")"
if command -v distrobox >/dev/null && [ -z "$CONTAINER_ID" ]; then
  exec distrobox enter maze-sim -- bash -c "cd '$PWD' && python3 -m pytest $*"
fi
exec python3 -m pytest "$@"
