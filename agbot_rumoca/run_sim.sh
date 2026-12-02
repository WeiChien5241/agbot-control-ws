#!/usr/bin/env bash
# Start the keyboard-driven Jackal corn-field sim, then open http://localhost:8080
#
#   ./run_sim.sh              run it (Ctrl-C to stop)
#   PORT=8090 ./run_sim.sh    use http 8090 / websocket 8091 (if 8080 is busy)
#   ./run_sim.sh --ros        drive it from ROS /cmd_vel instead of the keyboard
#                             (then run ros_bridge/rumoca_ros_bridge.py)
#   ./run_sim.sh --setup      one-time install: rumoca CLI, Node.js, viewer assets
#
# Why it cd's into ~/rumoca: the rumoca binary looks for the 3D viewer's web
# files in ./packages/rumoca-web/vendor relative to the CURRENT directory, so
# it must be started from a Rumoca checkout where those were built.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUMOCA_VERSION="v0.11.0"
RUMOCA_DIR="${RUMOCA_DIR:-$HOME/rumoca}"
NODE_VERSION="v22.12.0"
NODE_DIR="$HOME/.local/opt/node"
BIN_DIR="$HOME/.local/bin"
export PATH="$BIN_DIR:$NODE_DIR/bin:$PATH"

setup() {
  mkdir -p "$BIN_DIR" "$HOME/.local/opt"
  if ! command -v rumoca >/dev/null; then
    echo "== installing rumoca $RUMOCA_VERSION -> $BIN_DIR/rumoca"
    curl -fLsS "https://github.com/CogniPilot/rumoca/releases/download/$RUMOCA_VERSION/rumoca-linux-x86_64" \
      -o "$BIN_DIR/rumoca"
    chmod +x "$BIN_DIR/rumoca"
  fi
  if ! command -v node >/dev/null; then
    echo "== installing Node.js $NODE_VERSION -> $NODE_DIR (no sudo)"
    curl -fsSL "https://nodejs.org/dist/$NODE_VERSION/node-$NODE_VERSION-linux-x64.tar.xz" \
      | tar xJ -C "$HOME/.local/opt"
    ln -sfn "node-$NODE_VERSION-linux-x64" "$NODE_DIR"
  fi
  if [ ! -d "$RUMOCA_DIR" ]; then
    echo "== cloning Rumoca $RUMOCA_VERSION -> $RUMOCA_DIR"
    git clone --depth 1 -b "$RUMOCA_VERSION" https://github.com/CogniPilot/rumoca.git "$RUMOCA_DIR"
  fi
  if [ ! -f "$RUMOCA_DIR/packages/rumoca-web/vendor/three_viewer.js" ]; then
    echo "== building the 3D viewer web assets (one time, ~1 min)"
    npm --prefix "$RUMOCA_DIR/packages/rumoca-web" ci --no-audit --no-fund
    npm --prefix "$RUMOCA_DIR/packages/rumoca-web" run build
  fi
  rumoca --version
  echo "== setup done. Now run: $0"
}

BASE_SCENARIO="$HERE/rumoca-scenario.toml"
if [ "${1:-}" = "--ros" ]; then
  BASE_SCENARIO="$HERE/rumoca-scenario.ros.toml"
  [ -f "$HERE/ros_bridge/agbot_rumoca.bfbs" ] || python3 "$HERE/ros_bridge/make_bfbs.py"
fi

if [ "${1:-}" = "--setup" ]; then
  setup
  exit 0
fi

if ! command -v rumoca >/dev/null || [ ! -f "$RUMOCA_DIR/packages/rumoca-web/vendor/three_viewer.js" ]; then
  echo "Not set up yet. Run: $0 --setup" >&2
  exit 1
fi

SCENARIO="$BASE_SCENARIO"
PORT="${PORT:-8080}"
if [ "$PORT" != "8080" ] || [ "$BASE_SCENARIO" != "$HERE/rumoca-scenario.toml" ]; then
  # A generated copy, in the same directory so model/scene/asset paths still
  # resolve. The [schema] bfbs path is made absolute: rumoca resolves that one
  # from the current directory (~/rumoca), not from the scenario's.
  SCENARIO="$HERE/.rumoca-scenario.port$PORT.toml"
  sed -e "s/^port = 8080$/port = $PORT/" -e "s/^port = 8081$/port = $((PORT + 1))/" \
      -e "s#^bfbs = \[\"ros_bridge/#bfbs = [\"$HERE/ros_bridge/#" \
    "$BASE_SCENARIO" > "$SCENARIO"
fi
if (exec 3<>"/dev/tcp/127.0.0.1/$PORT") 2>/dev/null; then
  echo "Port $PORT is already in use: another sim is probably still running" >&2
  echo "(it would keep serving the OLD files). Stop it, or use PORT=8090 $0" >&2
  exit 1
fi

cd "$RUMOCA_DIR"
echo "Open http://localhost:$PORT in your browser (Chrome/Edge on Windows works with WSL)."
exec rumoca sim -c "$SCENARIO"
