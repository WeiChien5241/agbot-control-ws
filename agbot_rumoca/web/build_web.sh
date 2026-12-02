#!/usr/bin/env bash
# Assemble the static web version of the Jackal sim into web/dist/.
#
#   ./web/build_web.sh                 build
#   ./web/build_web.sh --serve         build, then serve on http://localhost:8095
#
# dist/ is a plain folder of files: any static host works (GitHub Pages, a lab
# web server, Netlify...). The Rumoca compiler comes from the official npm
# package @cognipilot/rumoca, downloaded with curl (no Node needed) and kept out
# of git (52 MB).
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # agbot_rumoca/web
PKG="$(cd "$HERE/.." && pwd)"                          # agbot_rumoca
DIST="$HERE/dist"
RUMOCA_NPM_VERSION="${RUMOCA_NPM_VERSION:-0.11.0}"
CACHE="$HERE/vendor/rumoca-$RUMOCA_NPM_VERSION"

if [ ! -f "$CACHE/rumoca_bind_wasm_bg.wasm" ]; then
  echo "== downloading @cognipilot/rumoca@$RUMOCA_NPM_VERSION from the npm registry"
  mkdir -p "$CACHE"
  curl -fsSL "https://registry.npmjs.org/@cognipilot/rumoca/-/rumoca-$RUMOCA_NPM_VERSION.tgz" \
    | tar xz -C "$CACHE" --strip-components=1
fi

rm -rf "$DIST"
mkdir -p "$DIST/vendor/rumoca"
cp "$HERE/index.html" "$HERE/main.js" "$DIST/"
# The model is served as .mo.txt: a second JackalSkidSteer.mo under agbot_rumoca/
# makes `rumoca ... --source-root agbot_rumoca` stop on a duplicate class, and
# browsers display .txt instead of downloading it.
cp "$PKG/JackalSkidSteer.mo" "$DIST/JackalSkidSteer.mo.txt"
cp "$PKG/rumoca-scenario.toml" "$PKG/jackal_field_scene.js" "$DIST/"
cp -r "$PKG/assets" "$DIST/assets"
for f in rumoca_bind_wasm.js rumoca_bind_wasm_bg.wasm rumoca_interactive.js rumoca_runtime.js \
         rumoca_touch_controls.js rumoca_diffsol.js rumoca_galec.js LICENSE; do
  cp "$CACHE/$f" "$DIST/vendor/rumoca/"
done
touch "$DIST/.nojekyll"   # GitHub Pages: serve files as-is
echo "== built $DIST ($(du -sh "$DIST" | cut -f1))"

if [ "${1:-}" = "--serve" ]; then
  echo "== open http://localhost:8095  (Ctrl-C to stop)"
  exec python3 -m http.server --directory "$DIST" 8095
fi
