// Static, serverless version of the Jackal sim: the browser downloads the
// Rumoca compiler (WebAssembly), compiles JackalSkidSteer.mo, and steps it in
// real time with the same scenario and 3D scene the desktop ./run_sim.sh uses.
// This is how CogniPilot's own playground runs interactive scenarios
// (createInteractiveSimulation from the @cognipilot/rumoca npm package).

import * as THREE_NS from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

const RUMOCA = new URL("./vendor/rumoca/", location.href);
const bar = document.getElementById("bar");
const stage = document.getElementById("stage");
const say = (text, frac) => {
  stage.textContent = text;
  if (frac !== undefined) bar.style.width = `${Math.round(frac * 100)}%`;
};

async function fetchWithProgress(url, label, from, to) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`);
  const total = Number(res.headers.get("content-length")) || 52.6e6;
  const reader = res.body.getReader();
  const chunks = [];
  let got = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    got += value.length;
    say(`${label} ${(got / 1e6).toFixed(1)} / ${(total / 1e6).toFixed(0)} MB`, from + (to - from) * Math.min(1, got / total));
  }
  const out = new Uint8Array(got);
  let off = 0;
  for (const c of chunks) { out.set(c, off); off += c.length; }
  return out;
}

async function main() {
  // The runtime and scene expect THREE.GLTFLoader / api.GLTFLoader; a module
  // namespace is frozen, so build a plain object with it added.
  const THREE = { ...THREE_NS, GLTFLoader };

  say("loading the Rumoca compiler", 0.02);
  const wasm = await import(new URL("rumoca_bind_wasm.js", RUMOCA).href);
  const bytes = await fetchWithProgress(new URL("rumoca_bind_wasm_bg.wasm", RUMOCA), "downloading compiler", 0.02, 0.8);
  say("starting the compiler", 0.82);
  await wasm.default({ module_or_path: bytes });
  await wasm.wasm_init?.(0);
  const runtime = await import(new URL("rumoca_interactive.js", RUMOCA).href);

  say("loading the Jackal model and corn field", 0.86);
  const text = (p) => fetch(p).then((r) => { if (!r.ok) throw new Error(`${p}: HTTP ${r.status}`); return r.text(); });
  const [source, scenarioToml, scriptText] = await Promise.all([
    text("./JackalSkidSteer.mo.txt"), text("./rumoca-scenario.toml"), text("./jackal_field_scene.js"),
  ]);
  // Rumoca's own TOML reader turns the scenario into the config tree the runtime wants.
  const parsed = JSON.parse(wasm.scenario_get_scenario_config_full(
    JSON.stringify({ "rumoca-scenario.toml": scenarioToml }), "rumoca-scenario.toml"));
  if (!parsed.ok || !parsed.config) throw new Error(`scenario parse failed: ${JSON.stringify(parsed).slice(0, 400)}`);

  say("compiling JackalSkidSteer.mo in your browser", 0.9);
  const runner = await runtime.createInteractiveSimulation({
    wasm,
    THREE,
    source,
    modelName: "JackalSkidSteer",
    config: parsed.config,
    container: document.getElementById("sim"),
    scriptText,
    assetBaseUrl: new URL("./assets/", location.href).href,
    onStatus: (s) => say(s, 0.95),
    onError: (e) => fail(e),
  });
  runner.start();
  window.__agbotRunner = runner;
  say("running", 1);
  setTimeout(() => document.getElementById("loader").remove(), 250);
  document.getElementById("sim").focus?.();
}

function fail(e) {
  console.error(e);
  stage.className = "err";
  stage.textContent = `Could not start: ${e?.message || e}`;
}

main().catch(fail);
