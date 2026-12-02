#!/usr/bin/env bash
# Start the keyboard-driven Jackal corn-field sim, then open http://localhost:8080
#
#   ./run_sim.sh            run it (Ctrl-C to stop)
#   ./run_sim.sh --setup    one-time install: rumoca CLI, Node.js, viewer assets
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

if [ "${1:-}" = "--setup" ]; then
  setup
  exit 0
fi

if ! command -v rumoca >/dev/null || [ ! -f "$RUMOCA_DIR/packages/rumoca-web/vendor/three_viewer.js" ]; then
  echo "Not set up yet. Run: $0 --setup" >&2
  exit 1
fi

cd "$RUMOCA_DIR"
echo "Open http://localhost:8080 in your browser (Chrome/Edge on Windows works with WSL)."
exec rumoca sim -c "$HERE/rumoca-scenario.toml"
