#!/usr/bin/env bash
# Start the Blucy HMI (firmware/HMI-devs) in WSL with its own Python
# environment (.venv-hmi). Its settings are in ~/.blucy-logger/config.json;
# for the simulator, broker-ip must be 127.0.0.1 and the closed-loop launcher
# must run with --hmi.
set -eu
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
python="$root/.venv-hmi/bin/python"
if [ ! -x "$python" ]; then
  echo "Missing $root/.venv-hmi. Create it as described in WORKFLOW_A_GUIDE.md (HMI connection)." >&2
  exit 1
fi
if ! ss -Hltn 'sport = :1883' 2>/dev/null | grep -q .; then
  echo "Note: nothing listens on port 1883 yet; start run_closed_loop.sh --hmi first." >&2
fi
cd "$root/firmware/HMI-devs"
# Hide two harmless warnings that repeat on every redraw (pyqtgraph and the
# icons); everything else, including real errors, is still shown.
exec "$python" main.py 2> >(grep --line-buffered -vE \
  '^QGraphicsItem::itemTransform: null pointer passed$|^qt\.svg: Invalid path data; path truncated\.$' >&2)
