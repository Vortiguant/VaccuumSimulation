import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";

// Scene constants
const FLOOR_SIZE = 30;
const GRID_SIZE = 22;
const CELL_SIZE = FLOOR_SIZE / GRID_SIZE;
const MAX_DEBRIS = 450;

// Simulation state
const state = {
  speedMultiplier: 1,
  paused: false,
  aiVision: false,
  totalDebris: 180,
  cleaned: 0,
};

let renderer, scene, camera, controls;
let vacuum;
let debrisMesh, debrisPool = [];
let coverageMesh, coverageGrid = [];
let aiGroup, pathLine, targetMarker, detectionPoints, sensorRing, gridHelper;
let puffPool = [];
let obstacles = [];
let debrisHeatmap = [];
let path = [];
let waypointIndex = 0;
let lastPlanTime = 0;
const clock = new THREE.Clock();

// UI elements
const ui = {
  mode: document.getElementById("mode-label"),
  progress: document.getElementById("progress-bar"),
  progressLabel: document.getElementById("progress-label"),
  waypoint: document.getElementById("waypoint-label"),
  toggleView: document.getElementById("toggle-view"),
  pause: document.getElementById("pause-resume"),
  reset: document.getElementById("reset"),
  speed: document.getElementById("speed"),
  density: document.getElementById("density"),
};

init();
animate();

function init() {
  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.8));
  renderer.shadowMap.enabled = true;
  document.body.appendChild(renderer.domElement);

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x050a11);

  camera = new THREE.PerspectiveCamera(55, window.innerWidth / window.innerHeight, 0.1, 200);
  camera.position.set(15, 14, 15);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(0, 0, 0);

  setupLights();
  createEnvironment();
  createVacuum();
  createDebris();
  createPuffSystem();
  createCoverageOverlay();
  createAIOverlay();
  seedDebris(state.totalDebris);
  resetNavigation();
  bindUI();
  window.addEventListener("resize", onResize);
}

function setupLights() {
  const hemi = new THREE.HemisphereLight(0xcce6ff, 0x0a0a0a, 0.55);
  scene.add(hemi);

  const dir = new THREE.DirectionalLight(0xffffff, 0.9);
  dir.position.set(8, 14, 6);
  dir.castShadow = true;
  dir.shadow.mapSize.set(1024, 1024);
  scene.add(dir);

  const fill = new THREE.PointLight(0x66aaff, 0.4);
  fill.position.set(-8, 5, -6);
  scene.add(fill);
}

function createEnvironment() {
  const floorGeo = new THREE.PlaneGeometry(FLOOR_SIZE, FLOOR_SIZE, 1, 1);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0x0f1623,
    roughness: 0.8,
    metalness: 0.05,
  });
  const floor = new THREE.Mesh(floorGeo, floorMat);
  floor.receiveShadow = true;
  floor.rotation.x = -Math.PI / 2;
  scene.add(floor);

  // Perimeter lips to keep the robot in bounds
  const wallMat = new THREE.MeshStandardMaterial({ color: 0x141c2c, roughness: 0.7 });
  const north = new THREE.Mesh(new THREE.BoxGeometry(FLOOR_SIZE, 0.35, 0.5), wallMat);
  north.position.set(0, 0.175, FLOOR_SIZE / 2);
  north.castShadow = north.receiveShadow = true;
  scene.add(north);

  const south = north.clone();
  south.position.z = -FLOOR_SIZE / 2;
  scene.add(south);

  const east = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.35, FLOOR_SIZE), wallMat);
  east.position.set(FLOOR_SIZE / 2, 0.175, 0);
  east.castShadow = east.receiveShadow = true;
  scene.add(east);

  const west = east.clone();
  west.position.x = -FLOOR_SIZE / 2;
  scene.add(west);

  // Obstacles
  const obstacleMat = new THREE.MeshStandardMaterial({ color: 0x23395d, roughness: 0.6, metalness: 0.1 });
  const specs = [
    { size: [3.2, 1.0, 1.2], pos: [6, 0.5, -4] },
    { size: [2.8, 0.9, 2.0], pos: [-5, 0.45, 5] },
    { size: [1.6, 0.7, 3.4], pos: [-2, 0.35, -7] },
    { size: [2.2, 1.1, 1.6], pos: [4, 0.55, 7] },
  ];

  specs.forEach(({ size, pos }) => {
    const geo = new THREE.BoxGeometry(...size);
    const mesh = new THREE.Mesh(geo, obstacleMat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.position.set(...pos);
    scene.add(mesh);
    obstacles.push({
      mesh,
      halfSize: new THREE.Vector3(size[0] / 2, size[1] / 2, size[2] / 2),
      radius: Math.max(size[0], size[2]) * 0.6,
    });
  });
}

function createVacuum() {
  const group = new THREE.Group();

  const baseMat = new THREE.MeshStandardMaterial({ color: 0x1da0ff, metalness: 0.2, roughness: 0.35 });
  const trimMat = new THREE.MeshStandardMaterial({ color: 0x0a0f18, metalness: 0.1, roughness: 0.4 });

  const bodyGeo = new THREE.CylinderGeometry(0.65, 0.65, 0.2, 38);
  const body = new THREE.Mesh(bodyGeo, baseMat);
  body.castShadow = true;
  body.receiveShadow = true;
  group.add(body);

  const topGeo = new THREE.CylinderGeometry(0.35, 0.4, 0.12, 20);
  const top = new THREE.Mesh(topGeo, trimMat);
  top.position.y = 0.18;
  group.add(top);

  const lidarGeo = new THREE.CylinderGeometry(0.08, 0.08, 0.12, 12);
  const lidar = new THREE.Mesh(lidarGeo, new THREE.MeshStandardMaterial({ color: 0xff6cf0, emissive: 0x7825ff }));
  lidar.position.y = 0.28;
  group.add(lidar);

  // Simple wheels
  const wheelGeo = new THREE.CylinderGeometry(0.12, 0.12, 0.28, 12);
  const wheelMat = new THREE.MeshStandardMaterial({ color: 0x0b0b0c, roughness: 0.9 });
  const leftWheel = new THREE.Mesh(wheelGeo, wheelMat);
  leftWheel.rotation.z = Math.PI / 2;
  leftWheel.position.set(0.25, -0.05, 0.2);
  group.add(leftWheel);

  const rightWheel = leftWheel.clone();
  rightWheel.position.z = -0.2;
  group.add(rightWheel);

  group.position.set(0, 0.12, 0);
  scene.add(group);

  vacuum = {
    group,
    velocity: new THREE.Vector3(),
    heading: new THREE.Vector3(1, 0, 0),
    baseSpeed: 2.2,
    cleanRadius: 0.7,
    sensorRange: 3.2,
  };
}

function createDebris() {
  debrisPool = Array.from({ length: MAX_DEBRIS }, () => ({
    position: new THREE.Vector3(),
    active: false,
  }));
  const geo = new THREE.IcosahedronGeometry(0.08, 0);
  const mat = new THREE.MeshStandardMaterial({
    color: 0xffb347,
    roughness: 0.35,
    metalness: 0.1,
  });
  debrisMesh = new THREE.InstancedMesh(geo, mat, MAX_DEBRIS);
  debrisMesh.castShadow = true;
  debrisMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
  scene.add(debrisMesh);
}

function createPuffSystem() {
  const geo = new THREE.SphereGeometry(0.08, 8, 8);
  const mat = new THREE.MeshBasicMaterial({
    color: 0x82ffe8,
    transparent: true,
    opacity: 0.8,
    depthWrite: false,
  });

  puffPool = Array.from({ length: 28 }, () => {
    const mesh = new THREE.Mesh(geo, mat.clone());
    mesh.visible = false;
    scene.add(mesh);
    return { mesh, life: 0 };
  });
}

function createCoverageOverlay() {
  const plane = new THREE.PlaneGeometry(CELL_SIZE * 0.98, CELL_SIZE * 0.98);
  const mat = new THREE.MeshBasicMaterial({
    color: 0x00ff99,
    transparent: true,
    opacity: 0.25,
    side: THREE.DoubleSide,
    depthWrite: false,
    vertexColors: true,
  });
  coverageMesh = new THREE.InstancedMesh(plane, mat, GRID_SIZE * GRID_SIZE);
  coverageMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
  coverageMesh.instanceColor = new THREE.InstancedBufferAttribute(new Float32Array(GRID_SIZE * GRID_SIZE * 3), 3);
  coverageMesh.renderOrder = 1;
  coverageMesh.visible = false;
  coverageGrid = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(0));

  let i = 0;
  for (let x = 0; x < GRID_SIZE; x++) {
    for (let z = 0; z < GRID_SIZE; z++) {
      const matrix = new THREE.Matrix4();
      const pos = worldFromCell(x, z);
      matrix.makeRotationX(-Math.PI / 2);
      matrix.setPosition(pos.x, 0.02, pos.z);
      coverageMesh.setMatrixAt(i, matrix);
      coverageMesh.instanceColor.setXYZ(i, 0, 0.4, 0.15);
      i++;
    }
  }
  coverageMesh.instanceMatrix.needsUpdate = true;
  coverageMesh.instanceColor.needsUpdate = true;
  scene.add(coverageMesh);
}

function createAIOverlay() {
  aiGroup = new THREE.Group();
  scene.add(aiGroup);
  aiGroup.visible = false;

  // Path line
  const pathGeo = new THREE.BufferGeometry();
  pathGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * 512), 3));
  const pathMat = new THREE.LineBasicMaterial({ color: 0x7cf1ff, linewidth: 2 });
  pathLine = new THREE.Line(pathGeo, pathMat);
  pathLine.frustumCulled = false;
  aiGroup.add(pathLine);

  // Target marker
  const markerGeo = new THREE.ConeGeometry(0.25, 0.6, 14);
  const markerMat = new THREE.MeshBasicMaterial({ color: 0x7cf1ff, transparent: true, opacity: 0.8 });
  targetMarker = new THREE.Mesh(markerGeo, markerMat);
  targetMarker.rotation.x = Math.PI;
  targetMarker.position.y = 0.35;
  aiGroup.add(targetMarker);

  // Sensor ring
  const segments = 64;
  const sensorPositions = new Float32Array((segments + 1) * 3);
  const r = vacuum?.sensorRange || 3;
  for (let i = 0; i <= segments; i++) {
    const a = (i / segments) * Math.PI * 2;
    sensorPositions[i * 3] = Math.cos(a) * r;
    sensorPositions[i * 3 + 1] = 0;
    sensorPositions[i * 3 + 2] = Math.sin(a) * r;
  }
  const sensorGeo = new THREE.BufferGeometry();
  sensorGeo.setAttribute("position", new THREE.BufferAttribute(sensorPositions, 3));
  sensorRing = new THREE.LineLoop(sensorGeo, new THREE.LineBasicMaterial({ color: 0xff7cf6 }));
  sensorRing.rotation.x = -Math.PI / 2;
  sensorRing.position.y = 0.02;
  aiGroup.add(sensorRing);

  // Detection points
  const detectGeo = new THREE.BufferGeometry();
  detectGeo.setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(3 * 256), 3));
  const detectMat = new THREE.PointsMaterial({
    color: 0xff7cf6,
    size: 0.14,
    transparent: true,
    opacity: 0.9,
    depthWrite: false,
  });
  detectionPoints = new THREE.Points(detectGeo, detectMat);
  aiGroup.add(detectionPoints);

  // Grid helper
  gridHelper = new THREE.GridHelper(FLOOR_SIZE, GRID_SIZE, 0x113355, 0x113355);
  gridHelper.position.y = 0.01;
  aiGroup.add(gridHelper);

  // Obstacle outlines
  obstacles.forEach((obs) => {
    const helper = new THREE.BoxHelper(obs.mesh, 0xff7cf6);
    helper.update();
    aiGroup.add(helper);
    obs.helper = helper;
  });
}

function bindUI() {
  ui.toggleView.addEventListener("click", () => {
    state.aiVision = !state.aiVision;
    aiGroup.visible = state.aiVision;
    coverageMesh.visible = state.aiVision;
    ui.mode.textContent = state.aiVision ? "AI Vision" : "Standard";
    ui.toggleView.textContent = state.aiVision ? "Standard View" : "Toggle AI Vision";
  });

  ui.pause.addEventListener("click", () => {
    state.paused = !state.paused;
    ui.pause.textContent = state.paused ? "Resume" : "Pause";
  });

  ui.reset.addEventListener("click", () => {
    resetEnvironment();
  });

  ui.speed.addEventListener("input", (e) => {
    state.speedMultiplier = parseFloat(e.target.value);
  });

  ui.density.addEventListener("input", (e) => {
    const val = parseInt(e.target.value, 10);
    ui.density.title = `${val} particles`;
    state.totalDebris = val;
    seedDebris(state.totalDebris);
    resetNavigation();
  });
}

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.05);

  controls.update();

  if (!state.paused) {
    updateNavigation(dt);
    updateSensors(dt);
    updatePuffs(dt);
  }

  updateUI();
  renderer.render(scene, camera);
}

function updateNavigation(dt) {
  const now = clock.elapsedTime;
  if (now - lastPlanTime > 1.2 || path.length === 0 || waypointIndex >= path.length) {
    planNewPath();
    lastPlanTime = now;
  }
  followPath(dt);
  avoidObstacles(dt);
  applyMotion(dt);
}

function followPath(dt) {
  if (!path.length) return;
  const waypoint = worldFromCell(path[waypointIndex].x, path[waypointIndex].z);
  ui.waypoint.textContent = `${path[waypointIndex].x}, ${path[waypointIndex].z}`;

  const targetVec = new THREE.Vector3(waypoint.x, vacuum.group.position.y, waypoint.z);
  const toTarget = targetVec.clone().sub(vacuum.group.position);
  const distance = toTarget.length();

  if (distance < 0.25 && waypointIndex < path.length - 1) {
    waypointIndex++;
    return;
  }

  const desiredDir = toTarget.normalize();
  const desiredSpeed = vacuum.baseSpeed * state.speedMultiplier;
  const desiredVel = desiredDir.multiplyScalar(desiredSpeed);

  vacuum.velocity.lerp(desiredVel, 0.08);
  vacuum.heading.lerp(desiredDir, 0.12);

  const yaw = Math.atan2(vacuum.heading.x, vacuum.heading.z);
  vacuum.group.rotation.y = yaw;
}

function avoidObstacles(dt) {
  const pos = vacuum.group.position;
  let steer = new THREE.Vector3();

  obstacles.forEach((obs) => {
    const closest = new THREE.Vector3(
      THREE.MathUtils.clamp(pos.x, obs.mesh.position.x - obs.halfSize.x, obs.mesh.position.x + obs.halfSize.x),
      pos.y,
      THREE.MathUtils.clamp(pos.z, obs.mesh.position.z - obs.halfSize.z, obs.mesh.position.z + obs.halfSize.z)
    );
    const away = pos.clone().sub(closest);
    const dist = away.length();
    if (dist < vacuum.sensorRange) {
      const strength = THREE.MathUtils.clamp(1 - dist / vacuum.sensorRange, 0, 1);
      steer.add(away.normalize().multiplyScalar(strength * 3));
    }
  });

  // Keep inside bounds
  const margin = FLOOR_SIZE * 0.48;
  if (Math.abs(pos.x) > margin - 0.8) steer.x += pos.x > 0 ? -2 : 2;
  if (Math.abs(pos.z) > margin - 0.8) steer.z += pos.z > 0 ? -2 : 2;

  vacuum.velocity.add(steer.multiplyScalar(dt));
}

function applyMotion(dt) {
  const pos = vacuum.group.position;
  pos.addScaledVector(vacuum.velocity, dt);
  const maxSpeed = vacuum.baseSpeed * state.speedMultiplier * 1.4;
  if (vacuum.velocity.length() > maxSpeed) {
    vacuum.velocity.setLength(maxSpeed);
  }
  pos.y = 0.12;
  sensorRing.position.set(pos.x, 0.02, pos.z);
}

function planNewPath() {
  buildDebrisHeatmap();
  const start = cellFromWorld(vacuum.group.position.x, vacuum.group.position.z);
  if (!start) return;
  const target = selectTargetCell();
  if (!target) return;

  const result = aStar(start, target);
  path = result;
  waypointIndex = 0;
  updatePathLine();
  const targetPos = worldFromCell(target.x, target.z);
  targetMarker.position.set(targetPos.x, 0.35, targetPos.z);
  targetMarker.visible = true;
}

function buildDebrisHeatmap() {
  debrisHeatmap = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(0));
  debrisPool.forEach((d) => {
    if (!d.active) return;
    const cell = cellFromWorld(d.position.x, d.position.z);
    if (cell) debrisHeatmap[cell.x][cell.z] += 1;
  });
}

function selectTargetCell() {
  let best = null;
  let bestScore = -Infinity;
  for (let x = 0; x < GRID_SIZE; x++) {
    for (let z = 0; z < GRID_SIZE; z++) {
      const debrisCount = debrisHeatmap[x][z];
      const coverage = coverageGrid[x][z];
      const score = debrisCount * 1.3 + (1 - coverage) * 0.5;
      if (score > bestScore) {
        bestScore = score;
        best = { x, z };
      }
    }
  }
  return best;
}

function aStar(start, goal) {
  const dirs = [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ];
  const key = (x, z) => `${x},${z}`;
  const open = new Set([key(start.x, start.z)]);
  const cameFrom = new Map();
  const g = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(Infinity));
  const f = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(Infinity));
  g[start.x][start.z] = 0;
  f[start.x][start.z] = heuristic(start, goal);

  while (open.size) {
    let current;
    let lowest = Infinity;
    for (const k of open) {
      const [cx, cz] = k.split(",").map(Number);
      if (f[cx][cz] < lowest) {
        lowest = f[cx][cz];
        current = { x: cx, z: cz };
      }
    }

    if (current.x === goal.x && current.z === goal.z) {
      return reconstructPath(cameFrom, current);
    }
    open.delete(key(current.x, current.z));

    for (const [dx, dz] of dirs) {
      const nx = current.x + dx;
      const nz = current.z + dz;
      if (!inBounds(nx, nz) || isBlockedCell(nx, nz)) continue;
      const tentative = g[current.x][current.z] + 1;
      if (tentative < g[nx][nz]) {
        cameFrom.set(key(nx, nz), current);
        g[nx][nz] = tentative;
        f[nx][nz] = tentative + heuristic({ x: nx, z: nz }, goal);
        open.add(key(nx, nz));
      }
    }
  }
  return [start]; // fallback
}

function heuristic(a, b) {
  return Math.abs(a.x - b.x) + Math.abs(a.z - b.z);
}

function reconstructPath(cameFrom, current) {
  const total = [current];
  const key = (x, z) => `${x},${z}`;
  while (cameFrom.has(key(current.x, current.z))) {
    current = cameFrom.get(key(current.x, current.z));
    total.push(current);
  }
  return total.reverse();
}

function isBlockedCell(x, z) {
  const world = worldFromCell(x, z);
  return obstacles.some((obs) => {
    const dx = Math.abs(world.x - obs.mesh.position.x);
    const dz = Math.abs(world.z - obs.mesh.position.z);
    return dx < obs.halfSize.x + 0.4 && dz < obs.halfSize.z + 0.4;
  });
}

function inBounds(x, z) {
  return x >= 0 && x < GRID_SIZE && z >= 0 && z < GRID_SIZE;
}

function updatePathLine() {
  const maxPoints = pathLine.geometry.getAttribute("position").count;
  const positions = pathLine.geometry.getAttribute("position");
  let i = 0;
  path.forEach((cell) => {
    if (i >= maxPoints) return;
    const w = worldFromCell(cell.x, cell.z);
    positions.setXYZ(i, w.x, 0.05, w.z);
    i++;
  });
  pathLine.geometry.setDrawRange(0, Math.max(i, 0));
  positions.needsUpdate = true;
}

function updateSensors(dt) {
  detectDebris();
  cleanNearby();
  if (aiGroup.visible) {
    obstacles.forEach((obs) => obs.helper && obs.helper.update());
  }
}

function detectDebris() {
  const positions = detectionPoints.geometry.getAttribute("position");
  let count = 0;
  const pos = vacuum.group.position;

  debrisPool.forEach((d) => {
    if (!d.active) return;
    if (count >= 256) return;
    const dist = d.position.distanceTo(pos);
    if (dist < vacuum.sensorRange) {
      positions.setXYZ(count, d.position.x, 0.08, d.position.z);
      count++;
    }
  });
  detectionPoints.geometry.setDrawRange(0, count);
  positions.needsUpdate = true;
}

function cleanNearby() {
  const pos = vacuum.group.position;
  let cleanedThisFrame = 0;
  debrisPool.forEach((d, i) => {
    if (!d.active) return;
    const dist = d.position.distanceTo(pos);
    if (dist < vacuum.cleanRadius) {
      spawnPuff(d.position);
      d.active = false;
      cleanedThisFrame++;
      state.cleaned++;
      const matrix = new THREE.Matrix4();
      matrix.makeScale(0.001, 0.001, 0.001);
      matrix.setPosition(-100, -10, -100);
      debrisMesh.setMatrixAt(i, matrix);
      debrisMesh.instanceMatrix.needsUpdate = true;
      updateCoverageAt(pos);
    }
  });

  if (cleanedThisFrame && state.cleaned >= state.totalDebris) {
    state.cleaned = state.totalDebris;
  }
}

function spawnPuff(position) {
  const puff = puffPool.find((p) => p.life <= 0);
  if (!puff) return;
  puff.life = 0.6;
  puff.mesh.visible = true;
  puff.mesh.position.copy(position).add(new THREE.Vector3(0, 0.05, 0));
  puff.mesh.material.opacity = 0.8;
}

function updatePuffs(dt) {
  puffPool.forEach((p) => {
    if (p.life <= 0) return;
    p.life -= dt;
    p.mesh.position.y += dt * 0.35;
    p.mesh.material.opacity = Math.max(p.life / 0.6, 0);
    if (p.life <= 0) {
      p.mesh.visible = false;
    }
  });
}

function updateCoverageAt(worldPos) {
  const cell = cellFromWorld(worldPos.x, worldPos.z);
  if (!cell) return;
  const idx = cell.x * GRID_SIZE + cell.z;
  coverageGrid[cell.x][cell.z] = Math.min(1, coverageGrid[cell.x][cell.z] + 0.12);
  const color = new THREE.Color().setHSL(0.35, 0.8, 0.4 + coverageGrid[cell.x][cell.z] * 0.3);
  coverageMesh.instanceColor.setXYZ(idx, color.r, color.g, color.b);
  coverageMesh.instanceColor.needsUpdate = true;
}

function applyDebrisMatrices() {
  debrisPool.forEach((d, i) => {
    const matrix = new THREE.Matrix4();
    if (d.active) {
      matrix.makeTranslation(d.position.x, 0.08, d.position.z);
    } else {
      matrix.makeTranslation(-100, -10, -100);
    }
    debrisMesh.setMatrixAt(i, matrix);
  });
  debrisMesh.instanceMatrix.needsUpdate = true;
}

function seedDebris(count) {
  state.totalDebris = Math.min(MAX_DEBRIS, count);
  state.cleaned = 0;
  debrisPool.forEach((d, i) => {
    if (i < state.totalDebris) {
      d.active = true;
      d.position.copy(randomFloorPoint());
    } else {
      d.active = false;
    }
  });
  coverageGrid = Array.from({ length: GRID_SIZE }, () => Array(GRID_SIZE).fill(0));
  let idx = 0;
  for (let x = 0; x < GRID_SIZE; x++) {
    for (let z = 0; z < GRID_SIZE; z++) {
      coverageMesh.instanceColor.setXYZ(idx, 0, 0.4, 0.15);
      idx++;
    }
  }
  coverageMesh.instanceColor.needsUpdate = true;
  applyDebrisMatrices();
  buildDebrisHeatmap();
}

function randomFloorPoint() {
  const margin = FLOOR_SIZE * 0.48;
  let x, z;
  let tries = 0;
  do {
    x = THREE.MathUtils.randFloatSpread(margin * 2 * 0.95);
    z = THREE.MathUtils.randFloatSpread(margin * 2 * 0.95);
    tries++;
  } while (isPointInObstacle(x, z, 0.6) && tries < 20);
  return new THREE.Vector3(x, 0, z);
}

function isPointInObstacle(x, z, radius = 0.5) {
  return obstacles.some((obs) => {
    const dx = Math.abs(x - obs.mesh.position.x);
    const dz = Math.abs(z - obs.mesh.position.z);
    return dx < obs.halfSize.x + radius && dz < obs.halfSize.z + radius;
  });
}

function resetNavigation() {
  vacuum.group.position.set(0, 0.12, 0);
  vacuum.velocity.set(0, 0, 0);
  path = [];
  waypointIndex = 0;
  lastPlanTime = 0;
  sensorRing.position.set(0, 0.02, 0);
  targetMarker.visible = false;
  pathLine.geometry.setDrawRange(0, 0);
}

function resetEnvironment() {
  seedDebris(state.totalDebris);
  resetNavigation();
}

function updateUI() {
  const pct = state.totalDebris ? Math.round((state.cleaned / state.totalDebris) * 100) : 0;
  ui.progress.style.width = `${pct}%`;
  ui.progressLabel.textContent = `${pct}%`;
}

function worldFromCell(x, z) {
  return {
    x: (x - GRID_SIZE / 2 + 0.5) * CELL_SIZE,
    z: (z - GRID_SIZE / 2 + 0.5) * CELL_SIZE,
  };
}

function cellFromWorld(x, z) {
  const cx = Math.floor(x / CELL_SIZE + GRID_SIZE / 2);
  const cz = Math.floor(z / CELL_SIZE + GRID_SIZE / 2);
  if (!inBounds(cx, cz)) return null;
  return { x: cx, z: cz };
}

function onResize() {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
}
