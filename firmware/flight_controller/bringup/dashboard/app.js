import * as THREE from "./vendor/three.module.js";
import { OrbitControls } from "./vendor/OrbitControls.js";

const STALE_AFTER_MS = 1500;
const ALTITUDE_SCALE = 0.25;
const POSITION_SCALE = 0.42;
const viewport = document.querySelector("#viewport");
const renderer = new THREE.WebGLRenderer({
  antialias: true,
  alpha: false,
  powerPreference: "high-performance",
});
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
viewport.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color("#0b1319");
const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 100);
const cameraOffsets = {
  follow: new THREE.Vector3(4.2, 3.8, 6.2),
  orbit: new THREE.Vector3(5.8, 5.2, 7.2),
  side: new THREE.Vector3(8, 2.4, 0.1),
  top: new THREE.Vector3(0, 9.5, 0.01),
};
camera.position.copy(cameraOffsets.orbit);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enableDamping = true;
orbit.dampingFactor = 0.075;
orbit.minDistance = 3.5;
orbit.maxDistance = 18;

scene.add(new THREE.HemisphereLight("#c6e2eb", "#1a252c", 2.1));
const keyLight = new THREE.DirectionalLight("#f4fbff", 3.0);
keyLight.position.set(-4, 8, 5);
scene.add(keyLight);
const rimLight = new THREE.PointLight("#36d5c1", 34, 15);
rimLight.position.set(4, 2, -4);
scene.add(rimLight);

const groundY = -0.82;
const floor = new THREE.Mesh(
  new THREE.PlaneGeometry(30, 30),
  new THREE.MeshStandardMaterial({ color: "#0c141a", roughness: 0.92, metalness: 0.06 }),
);
floor.rotation.x = -Math.PI / 2;
floor.position.y = groundY;
scene.add(floor);
const grid = new THREE.GridHelper(20, 40, "#30504e", "#1b3038");
grid.position.y = groundY + 0.008;
scene.add(grid);

const drone = new THREE.Group();
drone.rotation.order = "YXZ";
drone.visible = false;
scene.add(drone);
const carbon = new THREE.MeshStandardMaterial({
  color: "#111a21", metalness: 0.52, roughness: 0.38,
});
const shell = new THREE.MeshStandardMaterial({
  color: "#263640", metalness: 0.64, roughness: 0.3,
});
const teal = new THREE.MeshStandardMaterial({
  color: "#27b9a7", emissive: "#0b3934", metalness: 0.3, roughness: 0.34,
});
const frontMaterial = new THREE.MeshStandardMaterial({
  color: "#ff8056", emissive: "#542315", metalness: 0.25, roughness: 0.36,
});
const rearMaterial = new THREE.MeshStandardMaterial({
  color: "#42c5bb", emissive: "#123c3b", metalness: 0.25, roughness: 0.36,
});
const motorMetal = new THREE.MeshStandardMaterial({
  color: "#384751", metalness: 0.75, roughness: 0.28,
});

function box(parent, size, position, material) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(...size), material);
  mesh.position.set(...position);
  parent.add(mesh);
  return mesh;
}

function cylinder(parent, radiusTop, radiusBottom, height, position, material, segments = 20) {
  const mesh = new THREE.Mesh(
    new THREE.CylinderGeometry(radiusTop, radiusBottom, height, segments),
    material,
  );
  mesh.position.set(...position);
  parent.add(mesh);
  return mesh;
}

box(drone, [0.78, 0.16, 0.78], [0, 0, 0], carbon);
box(drone, [0.66, 0.09, 0.66], [0, 0.105, 0], shell);
box(drone, [0.3, 0.035, 0.28], [0, 0.17, 0.02], teal);
box(drone, [0.38, 0.2, 0.58], [0, -0.2, 0.08], motorMetal);
box(drone, [0.22, 0.1, 0.18], [0, -0.18, -0.29], frontMaterial);

const motorVisuals = [];
const motorLocations = [
  [-1, -1], [1, -1], [1, 1], [-1, 1],
];
for (const [index, [sx, sz]] of motorLocations.entries()) {
  const motorX = sx * 1.28;
  const motorZ = sz * 1.28;
  const isFront = sz < 0;
  const colorMaterial = isFront ? frontMaterial : rearMaterial;
  const start = new THREE.Vector3(sx * 0.22, -0.025, sz * 0.22);
  const end = new THREE.Vector3(motorX, -0.025, motorZ);
  const direction = new THREE.Vector3().subVectors(end, start);
  const arm = new THREE.Mesh(
    new THREE.CylinderGeometry(0.075, 0.095, direction.length(), 10),
    colorMaterial,
  );
  arm.position.copy(start).add(end).multiplyScalar(0.5);
  arm.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.normalize());
  drone.add(arm);

  cylinder(drone, 0.19, 0.21, 0.12, [motorX, 0.015, motorZ], carbon, 24);
  cylinder(drone, 0.14, 0.16, 0.11, [motorX, 0.13, motorZ], motorMetal, 24);
  const guard = new THREE.Mesh(
    new THREE.TorusGeometry(0.285, 0.035, 8, 32),
    colorMaterial,
  );
  guard.rotation.x = Math.PI / 2;
  guard.position.set(motorX, 0.19, motorZ);
  drone.add(guard);
  const indicator = new THREE.MeshStandardMaterial({
    color: isFront ? "#52362d" : "#254743",
    emissive: isFront ? "#ff8056" : "#42c5bb",
    emissiveIntensity: 0.025,
    metalness: 0.5,
    roughness: 0.3,
  });
  cylinder(drone, 0.095, 0.095, 0.035, [motorX, 0.205, motorZ], indicator, 20);
  const propeller = new THREE.Group();
  propeller.position.set(motorX, 0.245, motorZ);
  const discMaterial = new THREE.MeshBasicMaterial({
    color: isFront ? "#ff986f" : "#70ebd8",
    transparent: true,
    opacity: 0.04,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  const disc = new THREE.Mesh(new THREE.CircleGeometry(0.34, 32), discMaterial);
  disc.rotation.x = -Math.PI / 2;
  disc.position.y = -0.003;
  propeller.add(disc);
  const bladeMaterial = new THREE.MeshStandardMaterial({
    color: "#c5d3d8",
    transparent: true,
    opacity: 0.76,
    roughness: 0.45,
  });
  const bladeA = box(propeller, [0.64, 0.014, 0.075], [0, 0, 0], bladeMaterial);
  bladeA.rotation.y = Math.PI / 9;
  const bladeB = box(propeller, [0.64, 0.014, 0.075], [0, 0, 0], bladeMaterial);
  bladeB.rotation.y = -Math.PI / 9;
  drone.add(propeller);
  motorVisuals.push({ discMaterial, indicator, propeller, rpm: 0 });
}

const nose = new THREE.Mesh(
  new THREE.ConeGeometry(0.13, 0.34, 3),
  new THREE.MeshStandardMaterial({
    color: "#ff895c", emissive: "#542315", metalness: 0.2, roughness: 0.3,
  }),
);
nose.rotation.x = -Math.PI / 2;
nose.position.set(0, 0.045, -0.62);
drone.add(nose);
box(drone, [0.04, 0.018, 0.2], [0, 0.11, -0.52], frontMaterial);

const shadow = new THREE.Mesh(
  new THREE.CircleGeometry(0.72, 32),
  new THREE.MeshBasicMaterial({
    color: "#020608", transparent: true, opacity: 0.48, depthWrite: false,
  }),
);
shadow.rotation.x = -Math.PI / 2;
shadow.position.y = groundY + 0.015;
scene.add(shadow);

const dropGeometry = new THREE.BufferGeometry();
dropGeometry.setAttribute("position", new THREE.Float32BufferAttribute(new Float32Array(6), 3));
const dropLine = new THREE.Line(
  dropGeometry,
  new THREE.LineBasicMaterial({ color: "#54dbc8", transparent: true, opacity: 0.65 }),
);
scene.add(dropLine);

const state = {
  wsConnected: false,
  socket: null,
  link: null,
  lastStateAt: null,
  targetPosition: new THREE.Vector3(),
  targetQuaternion: new THREE.Quaternion(),
  attitude: null,
  altitude: 0,
  motors: null,
  simulatedMotors: null,
  telemetryArmed: false,
  controllerState: null,
  failsafe: null,
  cameraMode: "orbit",
  cameraTransition: false,
  rttMs: null,
};

function finiteArray(values, length) {
  return Array.isArray(values) && values.length === length &&
    values.every(Number.isFinite);
}

function fixed(value, places = 1) {
  return Number.isFinite(value) ? value.toFixed(places) : "—";
}

function setValue(id, value, suffix = "°") {
  document.querySelector(`#${id}`).innerHTML = `${value}<small>${suffix}</small>`;
}

function updateMotors(commands) {
  if (!Array.isArray(commands) || commands.length !== 4 ||
      commands.some((value) => !Number.isInteger(value) || value < 0 || value > 1000)) {
    state.motors = null;
    return;
  }
  state.motors = commands;
  commands.forEach((value, index) => {
    const motorNumber = index + 1;
    document.querySelector(`#m${motorNumber}Value`).textContent = String(value);
    document.querySelector(`#m${motorNumber}Bar`).style.width = `${value / 10}%`;
    const visual = motorVisuals[index];
    if (visual) {
      visual.indicator.emissiveIntensity = 0.025 + value / 1000 * 0.55;
      visual.discMaterial.opacity = 0.025 + value / 1000 * 0.31;
      visual.rpm = value / 1000 * 2400;
    }
  });
}

function updateSimulation(message) {
  const payload = message && message.state;
  if (!payload || !payload.simulation || !payload.link) return;
  const simulation = payload.simulation;
  const truth = simulation.ground_truth || simulation;
  const attitude = truth.attitude_deg;
  const position = truth.position_ned_m || simulation.position_ned_m;
  if (!finiteArray(attitude, 3) || !finiteArray(position, 3)) return;

  state.link = payload.link;
  state.lastStateAt = Date.now();
  state.attitude = attitude;
  state.altitude = Number.isFinite(truth.altitude_m) ?
    Math.max(0, truth.altitude_m) : Math.max(0, -position[2]);
  const altitude = Math.min(20, state.altitude);
  state.targetPosition.set(
    position[1] * POSITION_SCALE,
    altitude * ALTITUDE_SCALE,
    -position[0] * POSITION_SCALE,
  );
  const radians = Math.PI / 180;
  state.targetQuaternion.setFromEuler(new THREE.Euler(
    attitude[1] * radians,
    -attitude[2] * radians,
    -attitude[0] * radians,
    "YXZ",
  ));
  state.failsafe = payload.link.failsafe || null;
  state.telemetryArmed = Boolean(payload.link.armed);
  state.controllerState = payload.mcu && payload.mcu.armed ? "ARMED" : "DISARMED";
  updateMotors(payload.mcu && payload.mcu.commands);
  state.simulatedMotors = Array.isArray(simulation.motors) ? simulation.motors : null;

  document.querySelector("#sceneStatus").textContent =
    state.telemetryArmed ? "ARMED · VIRTUAL ROTORS ACTIVE" : "DISARMED · VIRTUAL VEHICLE";
  document.querySelector("#altitudeFill").style.height = `${altitude / 20 * 100}%`;
  document.querySelector("#viewportAltitude").textContent = `${fixed(state.altitude, 2)} m`;
  document.querySelector("#altitudeGauge").style.height = `${altitude / 20 * 100}%`;

  setValue("rollValue", fixed(attitude[0], 1));
  setValue("pitchValue", fixed(attitude[1], 1));
  setValue("yawValue", fixed(attitude[2], 1));
  setValue("rollInstrument", fixed(attitude[0], 1));
  setValue("pitchInstrument", fixed(attitude[1], 1));
  setValue("yawInstrument", fixed(attitude[2], 1));
  setValue("altitudeInstrument", fixed(state.altitude, 2), "m");
  document.querySelector("#rollHorizon").style.transform =
    `translateY(${Math.max(-18, Math.min(18, attitude[1] * 0.8))}px) rotate(${-attitude[0]}deg)`;
  document.querySelector("#pitchHorizon").style.transform =
    `translateY(${Math.max(-18, Math.min(18, attitude[1] * 0.8))}px) rotate(${-attitude[0]}deg)`;
  document.querySelector("#yawNeedle").style.transform = `rotate(${-attitude[2]}deg)`;

  const timing = payload.link.timing || {};
  const targets = payload.link.target_rates_hz || {};
  setValue("physicsRate", fixed(timing.physics_hz, 1), "Hz");
  document.querySelector("#physicsTarget").textContent = fixed(targets.physics, 0);
  setValue("sensorRate", fixed(timing.sensor_tx_hz, 1), "Hz");
  document.querySelector("#sensorTarget").textContent = fixed(targets.sensor_tx, 0);
  setValue("mcuRate", fixed(timing.uart_rx_hz ?? payload.link.mcu_rx_hz, 1), "Hz");
  const rtt = Number.isFinite(payload.link.controller_rtt_ms) ?
    payload.link.controller_rtt_ms : state.rttMs;
  setValue("pilotRtt", fixed(rtt, 1), "ms");
  updateStatus();
}

function updateStatus() {
  const link = state.link;
  const stateAge = state.lastStateAt === null ?
    Infinity : Date.now() - state.lastStateAt;
  const wsLive = state.wsConnected && stateAge <= STALE_AFTER_MS;
  const mcuLive = Boolean(link && link.mcu_connected) && wsLive;
  const failReason = String(link && link.failsafe || state.failsafe || "").toUpperCase();
  let label = "DISARMED";
  let badgeClass = "state-badge";
  if (!state.wsConnected || stateAge > STALE_AFTER_MS) {
    label = "DISCONNECTED";
    badgeClass += " disconnected";
  } else if (failReason === "ESTOP") {
    label = "ESTOP";
    badgeClass += " estop";
  } else if (!mcuLive || failReason.includes("STALE")) {
    label = "MCU STALE";
    badgeClass += " stale";
  } else if (Boolean(link && link.armed)) {
    label = "ARMED";
    badgeClass += " armed";
  }
  const badge = document.querySelector("#stateBadge");
  badge.textContent = label;
  badge.className = badgeClass;
  document.querySelector("#wsDot").className = `dot ${state.wsConnected ? "online" : "offline"}`;
  document.querySelector("#mcuDot").className = `dot ${mcuLive ? "online" : "offline"}`;
  document.querySelector("#wsStatus").textContent = state.wsConnected ? "LIVE" : "OFFLINE";
  document.querySelector("#mcuStatus").textContent = mcuLive ? "LIVE" : "STALE";
  document.querySelector("#statusReason").textContent =
    label === "ARMED" ? "HIL ACTIVE" : label;
  document.querySelector("#statusDetail").textContent =
    (link && (link.mcu_stale_reason || link.last_error)) ||
    (label === "ARMED" ? "MCU commands are driving the virtual aircraft." :
      label === "DISARMED" ? "MCU link is healthy; vehicle is disarmed." :
        label === "ESTOP" ? "Emergency stop is latched." :
          label === "MCU STALE" ? "No fresh valid MCU telemetry; virtual propulsion is inhibited." :
            "Waiting for a live bridge and MCU telemetry.");
  document.querySelector("#viewportNotice").classList.toggle(
    "show", label === "DISCONNECTED" || label === "MCU STALE",
  );
  document.querySelector("#viewportNotice").textContent =
    label === "DISCONNECTED" ? "WEBSOCKET DISCONNECTED" : "MCU LINK STALE · VIRTUAL PROPULSION STOPPED";
  if (state.attitude === null) {
    document.querySelector("#sceneStatus").textContent = "WAITING FOR HIL STATE";
  }
}

function handleLegacyTelemetry(packet) {
  const fields = String(packet || "").trim().split(",");
  if (fields[0] === "ATTITUDE" && fields.length === 5) {
    const values = fields.slice(2).map(Number);
    if (values.every(Number.isFinite)) {
      state.attitude = values;
      setValue("rollValue", fixed(values[0]));
      setValue("pitchValue", fixed(values[1]));
      setValue("yawValue", fixed(values[2]));
    }
  } else if (fields[0] === "MOTOR" && fields.length === 6) {
    updateMotors(fields.slice(2).map(Number));
  } else if (fields[0] === "STATUS" && fields.length === 4) {
    state.telemetryArmed = fields[1] === "1";
    updateStatus();
  }
}

function connect() {
  fetch("/dashboard-config.json", { cache: "no-store" })
    .then((response) => {
      if (!response.ok) throw new Error(`Dashboard config HTTP ${response.status}`);
      return response.json();
    })
    .then(({ websocket_url: configuredUrl }) => {
      const url = new URL(configuredUrl || "/ws", window.location.href);
      url.protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
      url.hostname = window.location.hostname;
      url.pathname = "/ws";
      url.search = "";
      const socket = new WebSocket(url);
      state.socket = socket;
      socket.addEventListener("open", () => {
        state.wsConnected = true;
        updateStatus();
      });
      socket.addEventListener("message", (event) => {
        let message;
        try {
          message = JSON.parse(event.data);
        } catch {
          return;
        }
        if (message.type === "simulation_state") updateSimulation(message);
        else if (message.type === "telemetry") handleLegacyTelemetry(message.packet);
        else if (message.type === "pilot_rtt" && Number.isFinite(message.rtt_ms)) {
          state.rttMs = message.rtt_ms;
          setValue("pilotRtt", fixed(state.rttMs, 1), "ms");
        }
      });
      socket.addEventListener("close", () => {
        if (state.socket === socket) state.socket = null;
        state.wsConnected = false;
        updateStatus();
        window.setTimeout(connect, 1000);
      });
      socket.addEventListener("error", () => socket.close());
    })
    .catch(() => {
      state.wsConnected = false;
      updateStatus();
      window.setTimeout(connect, 1500);
    });
}

function resize() {
  const width = Math.max(1, viewport.clientWidth);
  const height = Math.max(1, viewport.clientHeight);
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(viewport);
resize();

function selectView(mode) {
  state.cameraMode = mode;
  state.cameraTransition = true;
  document.querySelectorAll("[data-view]").forEach((button) => {
    button.classList.toggle("active", button.dataset.view === mode);
  });
}
document.querySelectorAll("[data-view]").forEach((button) => {
  button.addEventListener("click", () => selectView(button.dataset.view));
});
document.querySelector("#resetCamera").addEventListener("click", () => {
  selectView("orbit");
  orbit.reset();
  orbit.target.set(0, 0, 0);
  camera.position.copy(cameraOffsets.orbit);
  orbit.update();
});
orbit.addEventListener("start", () => {
  state.cameraTransition = false;
});

function updateDropLine() {
  const positions = dropGeometry.attributes.position;
  positions.setXYZ(0, drone.position.x, groundY + 0.02, drone.position.z);
  positions.setXYZ(1, drone.position.x, drone.position.y - 0.08, drone.position.z);
  positions.needsUpdate = true;
  dropGeometry.computeBoundingSphere();
  shadow.position.x = drone.position.x;
  shadow.position.z = drone.position.z;
  const altitude = Math.max(0, drone.position.y / ALTITUDE_SCALE);
  const shadowScale = 1 + altitude * 0.025;
  shadow.scale.set(shadowScale, shadowScale, 1);
  shadow.material.opacity = Math.max(0.12, 0.48 - altitude * 0.016);
}

let previousFrame = performance.now();
function animate(now) {
  requestAnimationFrame(animate);
  const elapsed = Math.min(0.05, Math.max(0, (now - previousFrame) / 1000));
  previousFrame = now;
  const blend = 1 - Math.exp(-elapsed * 8);
  drone.position.lerp(state.targetPosition, blend);
  drone.quaternion.slerp(state.targetQuaternion, blend);
  drone.visible = state.attitude !== null;
  motorVisuals.forEach((visual, index) => {
    const direction = index % 2 === 0 ? 1 : -1;
    visual.propeller.rotation.y += direction * visual.rpm * Math.PI * 2 / 60 * elapsed;
  });
  updateDropLine();

  if (state.cameraMode === "follow") {
    const offset = cameraOffsets.follow;
    const cameraGoal = drone.position.clone().add(offset);
    camera.position.lerp(cameraGoal, blend);
    orbit.target.lerp(drone.position, blend);
  } else if (state.cameraTransition) {
    const offset = cameraOffsets[state.cameraMode];
    camera.position.lerp(offset, blend);
    orbit.target.lerp(new THREE.Vector3(0, 0, 0), blend);
    if (camera.position.distanceTo(offset) < 0.01) {
      camera.position.copy(offset);
      orbit.target.set(0, 0, 0);
      state.cameraTransition = false;
    }
  }
  orbit.update();
  renderer.render(scene, camera);
}

connect();
window.setInterval(updateStatus, 200);
requestAnimationFrame(animate);
