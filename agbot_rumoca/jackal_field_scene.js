// P-AgBot Jackal in a corn field: Three.js scene for the Rumoca SIL viewer.
//
// The PHYSICS (how the Jackal moves on soil) lives in JackalSkidSteer.mo and
// runs in the rumoca process. This file only DRAWS: it reads the pose and
// readouts the scenario streams ([signals.viewer]) and renders
//   - flat dirt with furrows, 6 corn rows 0.75 m apart (like the maize worlds),
//   - the Jackal from its real CAD (jackal_description STLs -> assets/models/*.glb)
//     with spinning wheels, the AgBot front camera and the Velodyne mast,
//   - a simulated VLP-16 LiDAR (16 beams, ray-cast here in JavaScript, the
//     same way CogniPilot's Microduck renders its ToF sensor in Three.js),
//   - a live front-camera feed (the view our segmentation model would see),
//   - plants that bend over when the robot drives into them (VISUAL ONLY: the
//     corn does not push back on the robot in this version).
//
// Coordinates: the model is ROS-style FLU (x forward, y left, z up). In this
// scene FLU (x, y, z) is drawn at Three.js (y, z, x), a proper rotation, so
// left stays left. The viewer's own conversion is (-y, z, x), a mirror; the
// scenario feeds it y_draw = -y and psi_draw = -psi so the "base" frame it
// builds agrees with this (see JackalSkidSteer.mo).

// ---------------------------------------------------------------- field layout
const FIELD = {
  rows: 6,
  rowSpacing: 0.75,   // m, same as the virtual_maize_field worlds
  rowStart: 2.0,      // m ahead of the spawn point
  rowLength: 14.0,    // m
  plantSpacing: 0.18, // m
};
const BASE_HEIGHT = 0.0635;         // base_link above ground (wheel r 0.098 - axle 0.0345)
const LIDAR_HEIGHT = 0.48;          // Velodyne beam centre above ground
const LIDAR_X = -0.125;             // agbot_lidar.urdf.xacro lidar_mount_x
const WHEELBASE = 0.262, TRACK = 0.37559, WHEEL_Z = 0.0345;
const FOOT_HALF_L = 0.255, FOOT_HALF_W = 0.215; // fender extents from the CAD

function rand(seed) {
  const x = Math.sin(seed * 12.9898 + 78.233) * 43758.5453;
  return x - Math.floor(x);
}

// --------------------------------------------------------------- textures
function soilTexture(THREE, renderer) {
  const c = document.createElement("canvas");
  c.width = c.height = 512;
  const g = c.getContext("2d");
  g.fillStyle = "#5c4129";
  g.fillRect(0, 0, 512, 512);
  // speckle and clods
  for (let i = 0; i < 9000; i++) {
    const x = rand(i) * 512, y = rand(i + 9e4) * 512;
    const v = rand(i + 2e5);
    const l = 22 + v * 22;
    g.fillStyle = `hsla(${26 + rand(i + 7e5) * 10}, ${30 + v * 20}%, ${l}%, ${0.25 + v * 0.5})`;
    const r = 0.6 + rand(i + 3e5) * (v > 0.97 ? 5 : 1.8);
    g.beginPath(); g.arc(x, y, r, 0, Math.PI * 2); g.fill();
  }
  // furrows along the texture's v axis (we align it with the rows)
  for (let k = 0; k < 8; k++) {
    const x = (k + 0.5) * 64;
    const grad = g.createLinearGradient(x - 20, 0, x + 20, 0);
    grad.addColorStop(0, "rgba(0,0,0,0)");
    grad.addColorStop(0.5, "rgba(20,12,6,0.28)");
    grad.addColorStop(1, "rgba(0,0,0,0)");
    g.fillStyle = grad;
    g.fillRect(x - 20, 0, 40, 512);
  }
  // a few crop-residue straws
  g.strokeStyle = "rgba(190,160,100,0.55)";
  for (let i = 0; i < 160; i++) {
    const x = rand(i + 5e5) * 512, y = rand(i + 6e5) * 512, a = rand(i + 8e5) * Math.PI;
    g.lineWidth = 0.8 + rand(i) * 1.2;
    g.beginPath(); g.moveTo(x, y); g.lineTo(x + Math.cos(a) * 14, y + Math.sin(a) * 14); g.stroke();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.anisotropy = renderer?.capabilities?.getMaxAnisotropy?.() ?? 1;
  return tex;
}

function grassTexture(THREE) {
  const c = document.createElement("canvas");
  c.width = c.height = 256;
  const g = c.getContext("2d");
  g.fillStyle = "#56703a";
  g.fillRect(0, 0, 256, 256);
  for (let i = 0; i < 6000; i++) {
    const v = rand(i + 11);
    g.fillStyle = `hsla(${80 + v * 25}, 35%, ${22 + v * 22}%, 0.6)`;
    g.fillRect(rand(i + 1e4) * 256, rand(i + 2e4) * 256, 1, 2 + v * 3);
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  return tex;
}

// A drooping, tapered corn leaf, built once and instanced thousands of times.
function leafGeometry(THREE) {
  const seg = 14, pos = [], idx = [];
  for (let i = 0; i <= seg; i++) {
    const u = i / seg;
    const out = 0.62 * u;                                   // horizontal reach
    const up = 0.30 * Math.sin(Math.PI * 0.55 * u) - 0.28 * u * u; // arch then droop
    const w = 0.045 * Math.pow(Math.sin(Math.PI * (0.04 + 0.92 * u)), 0.7) + 0.004;
    const twist = 0.5 * u;
    pos.push(out, up + w * Math.sin(twist), -w * Math.cos(twist));
    pos.push(out, up - w * Math.sin(twist), w * Math.cos(twist));
    if (i < seg) {
      const a = 2 * i;
      idx.push(a, a + 1, a + 2, a + 1, a + 3, a + 2);
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  geo.computeVertexNormals();
  return geo;
}

// A corn tassel: a thin central spike with a few drooping side branches,
// merged into one geometry so it can be instanced.
function tasselGeometry(THREE) {
  const parts = [new THREE.CylinderGeometry(0.004, 0.007, 0.32, 4).translate(0, 0.16, 0)];
  for (let i = 0; i < 6; i++) {
    const a = (i / 6) * Math.PI * 2;
    const g = new THREE.CylinderGeometry(0.002, 0.004, 0.2, 3).translate(0, 0.1, 0);
    g.rotateZ(0.95 + 0.2 * (i % 2));
    g.rotateY(a);
    g.translate(0, 0.06 + 0.025 * (i % 3), 0);
    parts.push(g);
  }
  const pos = [], nrm = [], idx = [];
  let off = 0;
  for (const g of parts) {
    const gi = g.index ? g.index.array : null;
    pos.push(...g.attributes.position.array);
    nrm.push(...g.attributes.normal.array);
    if (gi) for (const k of gi) idx.push(k + off);
    off += g.attributes.position.count;
  }
  const out = new THREE.BufferGeometry();
  out.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  out.setAttribute("normal", new THREE.Float32BufferAttribute(nrm, 3));
  out.setIndex(idx);
  return out;
}

// ---------------------------------------------------------------- corn field
function buildCorn(THREE, scene, s) {
  const plants = [];
  let seed = 1;
  for (let r = 0; r < FIELD.rows; r++) {
    const rowY = (r - (FIELD.rows - 1) / 2) * FIELD.rowSpacing;
    for (let x = FIELD.rowStart; x <= FIELD.rowStart + FIELD.rowLength; x += FIELD.plantSpacing) {
      seed++;
      if (rand(seed * 3.1) < 0.03) continue;  // occasional missing plant
      const px = x + (rand(seed) - 0.5) * 0.06;
      const py = rowY + (rand(seed + 0.5) - 0.5) * 0.04;
      plants.push({
        x: px, y: py, row: r,
        h: 1.55 + rand(seed + 1.7) * 0.5,
        yaw: (rand(seed + 2.3) - 0.5) * 0.9,
        seed,
        tilt: 0, tiltTarget: 0, tiltAxis: new THREE.Vector3(1, 0, 0),
      });
    }
  }

  const nLeaves = 9;
  const stalkGeo = new THREE.CylinderGeometry(0.010, 0.017, 1, 6).translate(0, 0.5, 0);
  const tasselGeo = tasselGeometry(THREE);
  const earGeo = new THREE.CylinderGeometry(0.022, 0.028, 0.18, 6).translate(0, 0.09, 0);
  const stalkMat = new THREE.MeshStandardMaterial({ color: 0x7f9a48, roughness: 0.8 });
  const leafMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.65, side: THREE.DoubleSide });
  const tasselMat = new THREE.MeshStandardMaterial({ color: 0xd9c27a, roughness: 0.9 });
  const earMat = new THREE.MeshStandardMaterial({ color: 0x9fae62, roughness: 0.8 });

  const n = plants.length;
  const stalks = new THREE.InstancedMesh(stalkGeo, stalkMat, n);
  const leaves = new THREE.InstancedMesh(leafGeometry(THREE), leafMat, n * nLeaves);
  const tassels = new THREE.InstancedMesh(tasselGeo, tasselMat, n);
  const ears = new THREE.InstancedMesh(earGeo, earMat, n);
  for (const m of [stalks, leaves, tassels, ears]) {
    m.castShadow = true;
    m.receiveShadow = true;
    m.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    scene.add(m);
  }

  const M = new THREE.Matrix4(), Q = new THREE.Quaternion(), E = new THREE.Euler();
  const V = new THREE.Vector3(), S = new THREE.Vector3(), col = new THREE.Color();
  plants.forEach((p, i) => {
    // Local transforms relative to the plant base (Three axes, y up).
    p.parts = [];
    p.parts.push([stalks, i, new THREE.Matrix4().compose(V.set(0, 0, 0), Q.identity(), S.set(1, p.h, 1))]);
    p.parts.push([tassels, i, new THREE.Matrix4().compose(V.set(0, p.h - 0.02, 0), Q.identity(), S.set(1, 1, 1))]);
    E.set(0, p.yaw, 0.45);
    p.parts.push([ears, i, new THREE.Matrix4().compose(V.set(0, p.h * 0.48, 0), Q.setFromEuler(E), S.set(1, 1, 1))]);
    for (let k = 0; k < nLeaves; k++) {
      const f = k / (nLeaves - 1);
      const hgt = p.h * (0.18 + 0.68 * f);
      // Corn leaves alternate sides and in rows tend to point ACROSS the row.
      const side = k % 2 ? 0 : Math.PI;
      const yaw = Math.PI / 2 + side + p.yaw + (rand(p.seed * 7 + k) - 0.5) * 0.9;
      const len = 1.05 - 0.45 * f + (rand(p.seed * 5 + k) - 0.5) * 0.2;
      E.set(0, yaw, 0);
      const mtx = new THREE.Matrix4().compose(V.set(0, hgt, 0), Q.setFromEuler(E), S.set(len, len, 1));
      p.parts.push([leaves, i * nLeaves + k, mtx]);
      const g = rand(p.seed * 13 + k);
      col.setHSL(0.22 + g * 0.06, 0.45 + g * 0.2, 0.22 + g * 0.12 + f * 0.04);
      leaves.setColorAt(i * nLeaves + k, col);
    }
    p.base = new THREE.Vector3(p.y, 0, p.x);
    placePlant(THREE, p);
  });
  leaves.instanceColor.needsUpdate = true;
  s.plants = plants;
  s.cornMeshes = [stalks, leaves, tassels, ears];
  s.plantsHit = 0;
}

const _tiltM = { m: null, q: null };
function placePlant(THREE, p) {
  if (!_tiltM.m) { _tiltM.m = new THREE.Matrix4(); _tiltM.q = new THREE.Quaternion(); }
  const world = new THREE.Matrix4().makeTranslation(p.base.x, p.base.y, p.base.z);
  if (p.tilt > 1e-3) {
    _tiltM.q.setFromAxisAngle(p.tiltAxis, p.tilt);
    world.multiply(_tiltM.m.makeRotationFromQuaternion(_tiltM.q));
  }
  const out = new THREE.Matrix4();
  for (const [mesh, idx, local] of p.parts) {
    out.multiplyMatrices(world, local);
    mesh.setMatrixAt(idx, out);
  }
  for (const [mesh] of p.parts) mesh.instanceMatrix.needsUpdate = true;
}

// --------------------------------------------------------------- scenery
function buildSky(THREE, scene) {
  const sky = new THREE.Mesh(
    new THREE.SphereGeometry(400, 32, 16),
    new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false, fog: false,
      uniforms: { sunDir: { value: new THREE.Vector3(0.45, 0.55, -0.7).normalize() } },
      vertexShader: `varying vec3 vDir; void main(){ vDir = normalize(position);
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position,1.0); }`,
      fragmentShader: `varying vec3 vDir; uniform vec3 sunDir;
        void main(){
          float h = max(vDir.y, 0.0);
          vec3 zenith = vec3(0.26,0.50,0.85), horizon = vec3(0.80,0.88,0.95);
          vec3 c = mix(horizon, zenith, pow(h, 0.55));
          float sd = max(dot(normalize(vDir), sunDir), 0.0);
          c += vec3(1.0,0.9,0.7) * (pow(sd, 600.0) * 3.0 + pow(sd, 12.0) * 0.25);
          if (vDir.y < 0.0) c = horizon * 0.92;
          gl_FragColor = vec4(c, 1.0);
        }`,
    })
  );
  scene.add(sky);
  scene.fog = new THREE.Fog(0xcfdde8, 60, 260);
  return sky;
}

function buildTreeline(THREE, scene) {
  const trunkMat = new THREE.MeshStandardMaterial({ color: 0x4a3626, roughness: 0.9 });
  const crownMat = new THREE.MeshStandardMaterial({ color: 0x3d5e2c, roughness: 0.95 });
  const trunk = new THREE.CylinderGeometry(0.25, 0.35, 4, 6).translate(0, 2, 0);
  const crown = new THREE.IcosahedronGeometry(3.2, 1);
  const N = 70;
  const trunks = new THREE.InstancedMesh(trunk, trunkMat, N);
  const crowns = new THREE.InstancedMesh(crown, crownMat, N);
  const M = new THREE.Matrix4(), col = new THREE.Color();
  for (let i = 0; i < N; i++) {
    const a = (i / N) * Math.PI * 2 + rand(i) * 0.06;
    const rad = 70 + rand(i + 40) * 25;
    const x = Math.cos(a) * rad, z = 8 + Math.sin(a) * rad;
    const sc = 0.8 + rand(i + 90) * 0.7;
    M.makeScale(sc, sc, sc).setPosition(x, 0, z);
    trunks.setMatrixAt(i, M);
    M.makeScale(sc * (1 + rand(i + 5) * 0.4), sc * (0.9 + rand(i + 6) * 0.5), sc).setPosition(x, 5.5 * sc, z);
    crowns.setMatrixAt(i, M);
    col.setHSL(0.27 + rand(i + 7) * 0.06, 0.35, 0.22 + rand(i + 8) * 0.1);
    crowns.setColorAt(i, col);
  }
  scene.add(trunks, crowns);
}

// ------------------------------------------------------------------- robot
async function buildJackal(THREE, GLTFLoader, scene, s) {
  const robot = new THREE.Group();      // follows the "base" viewer frame
  robot.name = "jackal";
  const lift = new THREE.Group();       // base_link sits BASE_HEIGHT above soil
  lift.position.y = BASE_HEIGHT;
  robot.add(lift);
  scene.add(robot);

  const loader = new GLTFLoader();
  const shade = (root) => root.traverse((o) => { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
  try {
    const body = (await loader.loadAsync("/assets/models/jackal_body.glb")).scene;
    shade(body);
    lift.add(body);
    const wheelProto = (await loader.loadAsync("/assets/models/jackal_wheel.glb")).scene;
    shade(wheelProto);
    s.wheels = [];
    for (const [fx, fy] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
      const w = wheelProto.clone();
      w.position.set(fy * TRACK / 2, WHEEL_Z, fx * WHEELBASE / 2);
      w.userData.left = fy > 0;
      lift.add(w);
      s.wheels.push(w);
    }
  } catch (e) {
    console.error("Jackal GLB load failed; drawing a box instead", e);
    const box = new THREE.Mesh(new THREE.BoxGeometry(0.43, 0.18, 0.51),
      new THREE.MeshStandardMaterial({ color: 0x333333 }));
    box.position.y = 0.09;
    lift.add(box);
    s.wheels = [];
  }

  // AgBot additions (agbot_bringup/urdf): front camera and the Velodyne mast.
  const metal = new THREE.MeshStandardMaterial({ color: 0x2a2a2a, roughness: 0.5, metalness: 0.4 });
  const cam = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.05, 0.03), metal);
  cam.position.set(0, 0.184 + 0.025, 0.19);
  const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.01, 12),
    new THREE.MeshStandardMaterial({ color: 0x111122, metalness: 0.9, roughness: 0.1 }));
  lens.rotation.x = Math.PI / 2;
  lens.position.set(0, 0.209, 0.208);
  const spacer = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.05, 0.10), metal);
  spacer.position.set(0, 0.184 + 0.025, LIDAR_X);
  const pillar = new THREE.Mesh(new THREE.BoxGeometry(0.04, 0.1484, 0.04), metal);
  pillar.position.set(0, 0.184 + 0.05 + 0.0742, LIDAR_X);
  const puck = new THREE.Mesh(new THREE.CylinderGeometry(0.0516, 0.0516, 0.0717, 24),
    new THREE.MeshStandardMaterial({ color: 0xd8d8d8, roughness: 0.35, metalness: 0.5 }));
  puck.position.set(0, LIDAR_HEIGHT - BASE_HEIGHT, LIDAR_X);
  const band = new THREE.Mesh(new THREE.CylinderGeometry(0.0525, 0.0525, 0.025, 24),
    new THREE.MeshStandardMaterial({ color: 0x101010, roughness: 0.2 }));
  band.position.copy(puck.position);
  for (const m of [cam, lens, spacer, pillar, puck, band]) { m.castShadow = true; lift.add(m); }

  // Soft contact shadow so the robot reads as sitting on the soil.
  const blob = new THREE.Mesh(new THREE.CircleGeometry(0.36, 24),
    new THREE.MeshBasicMaterial({ color: 0x000000, transparent: true, opacity: 0.28, depthWrite: false }));
  blob.rotation.x = -Math.PI / 2;
  blob.position.y = 0.003;
  blob.scale.set(1, 1.25, 1);
  robot.add(blob);

  // Driven-path trail.
  s.maxTrail = 4000;
  s.trailPos = new Float32Array(s.maxTrail * 3);
  s.trailCount = 0;
  s.trailGeo = new THREE.BufferGeometry();
  s.trailGeo.setAttribute("position", new THREE.BufferAttribute(s.trailPos, 3));
  s.trail = new THREE.Line(s.trailGeo, new THREE.LineBasicMaterial({ color: 0xffd040, transparent: true, opacity: 0.7 }));
  s.trail.frustumCulled = false;
  scene.add(s.trail);

  s.robot = robot;
}

// ------------------------------------------------------------------- LiDAR
// VLP-16: 16 channels from -15 to +15 deg, 360 deg sweep. 1 deg azimuth here
// (the real one is 0.2-0.4 deg) to keep it cheap. Corn is two cylinders per
// plant: a thin stalk that always returns, and a leafy canopy that returns a
// random ~55% of the time, which is roughly how sparse leaves behave.
const LIDAR = { channels: 16, azSteps: 360, maxRange: 25, hz: 8 };

function buildLidar(THREE, scene, s) {
  const n = LIDAR.channels * LIDAR.azSteps;
  s.lidarPos = new Float32Array(n * 3);
  s.lidarCol = new Float32Array(n * 3);
  s.lidarLocal = new Float32Array(n * 2); // robot-frame x,y for the top-down panel
  s.lidarHits = 0;
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(s.lidarPos, 3));
  geo.setAttribute("color", new THREE.BufferAttribute(s.lidarCol, 3));
  geo.setDrawRange(0, 0);
  s.lidarPoints = new THREE.Points(geo, new THREE.PointsMaterial({
    size: 0.025, vertexColors: true, sizeAttenuation: true, depthWrite: false, transparent: true, opacity: 0.95,
  }));
  s.lidarPoints.frustumCulled = false;
  scene.add(s.lidarPoints);
  s.lidarOn = true;
  s.lidarLast = -1;
  s.scanSeed = 0;
  s.elevTan = [];
  for (let c = 0; c < LIDAR.channels; c++) s.elevTan.push(Math.tan((-15 + 2 * c) * Math.PI / 180));
}

function heightColor(z, out, i) {
  // ground brown -> green -> yellow -> white with height (0 .. 2.2 m)
  const t = Math.max(0, Math.min(1, z / 2.2));
  const stops = [[0.55, 0.35, 0.2], [0.2, 0.85, 0.3], [0.95, 0.9, 0.2], [1, 1, 1]];
  const f = t * (stops.length - 1), k = Math.min(stops.length - 2, Math.floor(f)), u = f - k;
  for (let j = 0; j < 3; j++) out[i + j] = stops[k][j] * (1 - u) + stops[k + 1][j] * u;
}

function scanLidar(s, ox, oy, psi) {
  // ox, oy: lidar origin in world FLU; psi: robot yaw.
  const plants = s.plants;
  const near = [];
  for (const p of plants) {
    const dx = p.x - ox, dy = p.y - oy;
    if (dx * dx + dy * dy < LIDAR.maxRange * LIDAR.maxRange && p.tilt < 0.6) near.push(p);
  }
  const cand = [];
  let k = 0;
  const cp = Math.cos(psi), sp = Math.sin(psi);
  for (let a = 0; a < LIDAR.azSteps; a++) {
    const az = (a / LIDAR.azSteps) * Math.PI * 2;
    const dx = Math.cos(psi + az), dy = Math.sin(psi + az);
    cand.length = 0;
    for (const p of near) {
      const fx = ox - p.x, fy = oy - p.y;
      const b = dx * fx + dy * fy;
      const c0 = fx * fx + fy * fy;
      if (b > 0.0) continue; // plant behind this ray
      for (const [rad, zlo, zhi, prob] of [[0.016, 0, p.h, 1.0], [0.17, 0.25 * p.h, 0.92 * p.h, 0.55]]) {
        const disc = b * b - (c0 - rad * rad);
        if (disc <= 0) continue;
        const sq = Math.sqrt(disc);
        const t0 = -b - sq, t1 = -b + sq;
        if (t1 < 0.05) continue;
        cand.push([Math.max(t0, 0.05), t1, zlo, zhi, prob, p.seed * 31 + a]);
      }
    }
    cand.sort((u, v) => u[0] - v[0]);
    for (let ch = 0; ch < LIDAR.channels; ch++) {
      const te = s.elevTan[ch];
      let hitT = te < 0 ? LIDAR_HEIGHT / -te : Infinity; // ground
      for (const [t0, t1, zlo, zhi, prob, sd] of cand) {
        if (t0 >= hitT) break;
        const z0 = LIDAR_HEIGHT + te * t0, z1 = LIDAR_HEIGHT + te * t1;
        if (Math.max(z0, z1) < zlo || Math.min(z0, z1) > zhi) continue;
        if (prob < 1 && rand(sd + ch * 0.37 + s.scanSeed) > prob) continue;
        // first z inside [zlo, zhi] along the chord
        let t = t0;
        if (z0 > zhi) t = t0 + (zhi - z0) / te; else if (z0 < zlo) t = t0 + (zlo - z0) / te;
        hitT = Math.max(t0, Math.min(t1, t));
        break;
      }
      if (hitT > LIDAR.maxRange) continue;
      const wx = ox + dx * hitT, wy = oy + dy * hitT, wz = Math.max(0.01, LIDAR_HEIGHT + te * hitT);
      s.lidarPos[k * 3] = wy; s.lidarPos[k * 3 + 1] = wz; s.lidarPos[k * 3 + 2] = wx;
      heightColor(wz, s.lidarCol, k * 3);
      const rx = wx - ox, ry = wy - oy;
      s.lidarLocal[k * 2] = cp * rx + sp * ry;
      s.lidarLocal[k * 2 + 1] = -sp * rx + cp * ry;
      k++;
    }
  }
  s.scanSeed = (s.scanSeed || 0) + 1.618;
  s.lidarHits = k;
  const geo = s.lidarPoints.geometry;
  geo.attributes.position.needsUpdate = true;
  geo.attributes.color.needsUpdate = true;
  geo.setDrawRange(0, k);
}

// --------------------------------------------------------------- UI panels
function buildPanels(s, THREE, renderer) {
  const css = document.createElement("style");
  css.textContent = `
    #agbot-hud { position: fixed; left: 12px; top: 12px; z-index: 12; width: 300px;
      background: rgba(14,22,18,0.78); border: 1px solid rgba(160,200,120,0.25);
      border-radius: 8px; padding: 12px 14px; color: #e6eadf; font: 12px/1.55 monospace;
      backdrop-filter: blur(6px); }
    #agbot-hud .kicker { color: #9cc27a; letter-spacing: 0.12em; font-size: 10px; }
    #agbot-hud h1 { font: 600 22px/1.2 Georgia, serif; margin: 4px 0 8px; color: #fff; }
    #agbot-hud .row { display: flex; justify-content: space-between; }
    #agbot-hud .v { color: #ffd76a; font-weight: bold; }
    #agbot-hud .bar { height: 5px; background: rgba(255,255,255,0.12); border-radius: 3px; margin: 1px 0 5px; }
    #agbot-hud .bar > i { display: block; height: 100%; border-radius: 3px; background: #7cc060; width: 0; }
    #agbot-hud .sub { color: #93a08a; font-size: 10.5px; margin-top: 6px; }
    #agbot-sensors { position: fixed; right: 12px; top: 120px; z-index: 12; width: 276px;
      background: rgba(14,22,18,0.78); border: 1px solid rgba(160,200,120,0.25); border-radius: 8px;
      padding: 10px 12px; color: #e6eadf; font: 11px/1.5 monospace; backdrop-filter: blur(6px); }
    #agbot-sensors .t { color: #9cc27a; letter-spacing: 0.1em; font-size: 10px; margin: 2px 0 4px; }
    #agbot-sensors canvas { display: block; width: 252px; border-radius: 4px; background: #0a0f0c;
      border: 1px solid rgba(255,255,255,0.08); margin-bottom: 8px; }
  `;
  document.head.appendChild(css);
  const hud = document.createElement("div");
  hud.id = "agbot-hud";
  hud.innerHTML = `
    <div class="kicker">P-AGBOT / RUMOCA</div>
    <h1>Jackal in corn rows</h1>
    <div class="row"><span>speed</span><span><span class="v" id="ag-speed">0.00</span> m/s</span></div>
    <div class="row"><span>yaw rate</span><span><span class="v" id="ag-yaw">0.00</span> rad/s</span></div>
    <div class="row"><span>side-slip</span><span><span class="v" id="ag-vy">0.00</span> m/s</span></div>
    <div class="row"><span>motor torque</span><span><span class="v" id="ag-tq">0</span> % of max</span></div>
    <div class="bar"><i id="ag-tqbar"></i></div>
    <div class="row"><span>wheel slip</span><span><span class="v" id="ag-slip">0</span> %</span></div>
    <div class="row"><span>motor power</span><span><span class="v" id="ag-pw">0</span> W</span></div>
    <div class="row"><span>total mass</span><span><span class="v" id="ag-mass">0</span> kg</span></div>
    <div class="row"><span>tip margin</span><span><span class="v" id="ag-tip">0</span> %</span></div>
    <div class="row"><span>plants hit</span><span><span class="v" id="ag-hit">0</span></span></div>
    <div class="sub">W/S drive · A/D turn · C camera · L lidar · P panel · R reset</div>`;
  document.body.appendChild(hud);

  const sens = document.createElement("div");
  sens.id = "agbot-sensors";
  sens.innerHTML = `
    <div class="t">FRONT CAMERA · 80° HFOV · 0.27 m</div><canvas id="ag-cam" width="256" height="192"></canvas>
    <div class="t">VLP-16 TOP VIEW · 10 m RINGS 2 m</div><canvas id="ag-lidar" width="252" height="252"></canvas>
    <div id="ag-lidar-txt">0 returns</div>`;
  document.body.appendChild(sens);
  // The stock "Rumoca SIL" stats panel sits where our HUD goes; collapse it
  // (its + button still opens it) and push it below ours.
  const silHud = document.getElementById("hud");
  if (silHud) { silHud.classList.add("collapsed"); silHud.style.top = "330px"; }

  s.el = (id) => (s._els ||= {})[id] ||= document.getElementById(id);
  s.camCanvas = document.getElementById("ag-cam");
  s.camCtx = s.camCanvas.getContext("2d");
  s.camImage = s.camCtx.createImageData(256, 192);
  s.camRT = new THREE.WebGLRenderTarget(256, 192);
  s.camRT.texture.colorSpace = THREE.SRGBColorSpace;
  s.camPixels = new Uint8Array(256 * 192 * 4);
  // 80 deg horizontal FOV at 4:3 -> 64.7 deg vertical (agbot_camera.urdf.xacro)
  s.frontCam = new THREE.PerspectiveCamera(64.7, 4 / 3, 0.03, 300);
  s.lidarCanvas = document.getElementById("ag-lidar");
  s.lidarCtx = s.lidarCanvas.getContext("2d");
  s.panelOn = true;

  document.addEventListener("keydown", (e) => {
    if (e.repeat) return;
    if (e.code === "KeyL") {
      s.lidarOn = !s.lidarOn;
    } else if (e.code === "KeyP") {
      s.panelOn = !s.panelOn;
      sens.style.display = s.panelOn ? "" : "none";
    }
  });
}

function drawLidarPanel(s) {
  const g = s.lidarCtx, W = 252, c = W / 2, sc = c / 10; // 10 m to the edge
  g.fillStyle = "#0a0f0c";
  g.fillRect(0, 0, W, W);
  g.strokeStyle = "rgba(156,194,122,0.25)";
  for (let r = 2; r <= 10; r += 2) { g.beginPath(); g.arc(c, c, r * sc, 0, Math.PI * 2); g.stroke(); }
  if (s.lidarOn) {
    for (let i = 0; i < s.lidarHits; i++) {
      const z = s.lidarPos[i * 3 + 1];
      if (z < 0.08) continue; // skip ground returns, like a 2D scan of obstacles
      const x = s.lidarLocal[i * 2], y = s.lidarLocal[i * 2 + 1];
      const col = s.lidarCol;
      g.fillStyle = `rgb(${col[i * 3] * 255 | 0},${col[i * 3 + 1] * 255 | 0},${col[i * 3 + 2] * 255 | 0})`;
      g.fillRect(c - y * sc, c - x * sc, 1.6, 1.6); // robot forward = up
    }
  }
  g.fillStyle = "#ffd040";
  g.beginPath(); g.moveTo(c, c - 7); g.lineTo(c - 4, c + 4); g.lineTo(c + 4, c + 4); g.fill();
  s.el("ag-lidar-txt").textContent = s.lidarOn ? `${s.lidarHits} returns · ${LIDAR.hz} Hz` : "LiDAR off (L)";
}

function renderFrontCamera(THREE, s, robotMatrix) {
  const r = s.renderer;
  if (!r) return;
  const pos = new THREE.Vector3(0, 0.2725, 0.20).applyMatrix4(robotMatrix);
  const look = new THREE.Vector3(0, 0.2725, 1.2).applyMatrix4(robotMatrix);
  s.frontCam.position.copy(pos);
  s.frontCam.up.set(0, 1, 0);
  s.frontCam.lookAt(look);
  const lidarVis = s.lidarPoints.visible, trailVis = s.trail.visible;
  s.lidarPoints.visible = false; s.trail.visible = false;
  const prev = r.getRenderTarget();
  r.setRenderTarget(s.camRT);
  r.render(s.scene, s.frontCam);
  r.readRenderTargetPixels(s.camRT, 0, 0, 256, 192, s.camPixels);
  r.setRenderTarget(prev);
  s.lidarPoints.visible = lidarVis; s.trail.visible = trailVis;
  const d = s.camImage.data, src = s.camPixels, row = 256 * 4;
  for (let y = 0; y < 192; y++) d.set(src.subarray((191 - y) * row, (192 - y) * row), y * row);
  s.camCtx.putImageData(s.camImage, 0, 0);
}

// ------------------------------------------------------------------- hooks
ctx.onInit = async function (api) {
  const THREE = api.THREE, scene = api.scene, s = api.state, renderer = api.renderer;
  s.scene = scene;
  s.renderer = renderer;
  if (renderer) {
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.05;
  }
  if (api.camera) api.camera.far = 900;

  buildSky(THREE, scene);
  buildTreeline(THREE, scene);

  // Lighting: warm sun with a shadow box that follows the robot.
  scene.add(new THREE.HemisphereLight(0xcfe4ff, 0x6b5033, 0.85));
  const sun = new THREE.DirectionalLight(0xfff1d6, 2.2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -9, right: 9, top: 9, bottom: -9, near: 1, far: 60 });
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.02;
  scene.add(sun, sun.target);
  s.sun = sun;
  s.sunOffset = new THREE.Vector3(14, 20, -12);

  // Ground: tilled soil under the field, grass around it.
  const soil = soilTexture(THREE, renderer);
  const fieldW = FIELD.rows * FIELD.rowSpacing + 6, fieldL = FIELD.rowLength + 10;
  soil.repeat.set(fieldW / 6, fieldL / 6);
  const soilMat = new THREE.MeshStandardMaterial({ map: soil, bumpMap: soil, bumpScale: 0.6, roughness: 0.97 });
  const field = new THREE.Mesh(new THREE.PlaneGeometry(fieldW, fieldL), soilMat);
  field.rotation.x = -Math.PI / 2;
  field.position.set(0, 0, FIELD.rowStart + FIELD.rowLength / 2);
  field.receiveShadow = true;
  scene.add(field);
  const grass = grassTexture(THREE);
  grass.repeat.set(120, 120);
  const meadow = new THREE.Mesh(new THREE.PlaneGeometry(600, 600),
    new THREE.MeshStandardMaterial({ map: grass, roughness: 1 }));
  meadow.rotation.x = -Math.PI / 2;
  meadow.position.set(0, -0.005, 8);
  meadow.receiveShadow = true;
  scene.add(meadow);

  buildCorn(THREE, scene, s);
  buildLidar(THREE, scene, s);
  await buildJackal(THREE, api.GLTFLoader, scene, s);
  buildPanels(s, THREE, renderer);

  if (api.cam) {
    api.cam.dist = 4.2;
    api.cam.angle = Math.PI; // behind the robot (relative to its heading)
    api.cam.elev = 0.72;     // high enough to see over the 2 m corn; drag to change
  }
};

ctx.onFrame = function (api) {
  const THREE = api.THREE, s = api.state, get = api.get;
  if (!s.robot) return;
  const base = api.frames && api.frames.get("base");
  if (!base) return;
  s.robot.matrixAutoUpdate = false;
  s.robot.matrix.copy(base);
  s.robot.matrixWorldNeedsUpdate = true;

  const num = (k) => Number(get(k) ?? 0);
  const X = num("x"), Y = num("y"), psi = num("psi");

  // Wheels: spin about the axle (Three local x = FLU y).
  const thL = num("thL"), thR = num("thR");
  for (const w of s.wheels || []) w.rotation.x = w.userData.left ? thL : thR;

  // Trail (every ~3 cm).
  const last = s.trailCount > 0 ? (s.trailCount - 1) % s.maxTrail : -1;
  const lx = last >= 0 ? s.trailPos[last * 3 + 2] : 1e9, ly = last >= 0 ? s.trailPos[last * 3] : 1e9;
  if ((X - lx) ** 2 + (Y - ly) ** 2 > 0.0009) {
    const i = s.trailCount % s.maxTrail;
    s.trailPos[i * 3] = Y; s.trailPos[i * 3 + 1] = 0.012; s.trailPos[i * 3 + 2] = X;
    s.trailCount++;
    s.trailGeo.attributes.position.needsUpdate = true;
    s.trailGeo.setDrawRange(0, Math.min(s.trailCount, s.maxTrail));
  }

  // Plants the footprint drives into fall over (visual only).
  const c = Math.cos(psi), sn = Math.sin(psi), speed = num("speed");
  for (const p of s.plants) {
    const dx = p.x - X, dy = p.y - Y;
    if (dx * dx + dy * dy > 0.5) {
      if (p.tilt !== p.tiltTarget) { p.tilt += (p.tiltTarget - p.tilt) * 0.12; placePlant(THREE, p); }
      continue;
    }
    const lxp = c * dx + sn * dy, lyp = -sn * dx + c * dy;
    if (Math.abs(lxp) < FOOT_HALF_L + 0.02 && Math.abs(lyp) < FOOT_HALF_W + 0.02 && p.tiltTarget === 0 && speed > 0.02) {
      p.tiltTarget = 1.15 + rand(p.seed) * 0.3;
      // fall in the robot's direction of travel (FLU push dir -> Three axis)
      const sgn = num("vx") >= 0 ? 1 : -1;
      const push = new THREE.Vector3(sn * sgn, 0, c * sgn);
      p.tiltAxis.crossVectors(new THREE.Vector3(0, 1, 0), push).normalize();
      s.plantsHit++;
    }
    if (p.tilt !== p.tiltTarget) { p.tilt += (p.tiltTarget - p.tilt) * 0.12; placePlant(THREE, p); }
  }

  // Shadow box follows the robot.
  const pos = new THREE.Vector3().setFromMatrixPosition(base);
  // Exposed for automated browser checks (e.g. "does D turn right on screen?").
  window.__agbotDebug = { pos, camera: api.camera, psi };
  s.sun.target.position.copy(pos);
  s.sun.position.copy(pos).add(s.sunOffset);

  // A camera image never contains LiDAR dots: hide them in the front-camera view.
  s.lidarPoints.visible = s.lidarOn && api.cameraMode !== "front_camera";

  // LiDAR at its own rate.
  const now = performance.now();
  if (s.lidarOn && now - s.lidarLast > 1000 / LIDAR.hz) {
    s.lidarLast = now;
    const ox = X + c * LIDAR_X, oy = Y + sn * LIDAR_X;
    scanLidar(s, ox, oy, psi);
  }

  // Sensor panel at ~12 Hz.
  if (s.panelOn && (!s.panelLast || now - s.panelLast > 80)) {
    s.panelLast = now;
    renderFrontCamera(THREE, s, base);
    drawLidarPanel(s);
  }

  // HUD.
  if (!s.hudLast || now - s.hudLast > 100) {
    s.hudLast = now;
    s.el("ag-speed").textContent = speed.toFixed(2);
    s.el("ag-yaw").textContent = num("r").toFixed(2);
    s.el("ag-vy").textContent = num("vy").toFixed(3);
    const tq = num("torque_pct");
    s.el("ag-tq").textContent = tq.toFixed(0);
    const bar = s.el("ag-tqbar");
    bar.style.width = `${Math.min(100, tq)}%`;
    bar.style.background = tq > 90 ? "#e5533d" : tq > 60 ? "#e8b13a" : "#7cc060";
    s.el("ag-slip").textContent = num("slip_pct").toFixed(1);
    s.el("ag-pw").textContent = num("power_W").toFixed(1);
    s.el("ag-mass").textContent = num("total_mass").toFixed(1);
    s.el("ag-tip").textContent = num("tip_margin_pct").toFixed(0);
    s.el("ag-hit").textContent = String(s.plantsHit);
  }

  // Chase camera behind the robot's heading; mouse-drag orbits around it.
  if (api.cameraMode === "scene" && api.cam && api.camera) {
    const cam = api.cam;
    s.camPsi = s.camPsi === undefined ? psi : s.camPsi + Math.atan2(Math.sin(psi - s.camPsi), Math.cos(psi - s.camPsi)) * 0.06;
    const ang = cam.angle + s.camPsi;
    cam.target.lerp(new THREE.Vector3(pos.x, 0.35, pos.z), 0.12);
    api.camera.position.set(
      cam.target.x + cam.dist * Math.sin(ang) * Math.cos(cam.elev),
      cam.target.y + cam.dist * Math.sin(cam.elev),
      cam.target.z + cam.dist * Math.cos(ang) * Math.cos(cam.elev)
    );
    api.camera.lookAt(cam.target);
  }
};
