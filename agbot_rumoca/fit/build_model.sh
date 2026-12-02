#!/usr/bin/env bash
# Compile ../JackalSkidSteer.mo with Rumoca's C target and build the replay
# library that fit_model.py drives:  fit/build/libjackal_replay.so
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
B="$HERE/build"
rm -rf "$B" && mkdir -p "$B"
export PATH="$HOME/.local/bin:$PATH"
rumoca compile "$HERE/../JackalSkidSteer.mo" --target c-ode -o "$B" >/dev/null
gcc -O2 -fPIC -shared -I"$B" -o "$B/libjackal_replay.so" "$B/JackalSkidSteer_ode.c" "$HERE/replay.c" -lm
echo "built $B/libjackal_replay.so"
