const HEARTBEAT_MS = 1000 / 30;
const MAX_STICK_RADIUS = 0.46;
const ARM_HOLD_MS = 800;
const axes = { throttle: 0, yaw: 0, roll: 0, pitch: 0, arm: false, estop: false };
let socket = null;
let pilotOwner = false;
let sequence = 0;
let latestState = null;
let armTimer = null;
let armPointer = null;
const heartbeatTimes = new Map();
let lastRoundTripMs = null;
let leftTouch = null;
let rightTouch = null;
let heartbeatWorkerUrl = null;

const byId = (id) => document.getElementById(id);
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

function showMessage(message) {
  byId("controlMessage").textContent = message;
}

const ARM_GATE_LABELS = {
  READY_TO_ARM: "READY TO ARM",
  ARM_REQUESTED: "ARM REQUEST SENT — WAITING FOR MCU",
  ARMED: "ARMED",
  OBSERVER_ONLY: "BLOCKED: OBSERVER ONLY",
  NO_MCU_UART_RX: "BLOCKED: NO MCU UART RX",
  MCU_UART_STALE: "BLOCKED: MCU UART STALE",
  MCU_NOT_CALIBRATED: "BLOCKED: MCU NOT CALIBRATED",
  MCU_SENSOR_INVALID: "BLOCKED: MCU SENSOR INVALID",
  MCU_ARM_NOT_CONFIRMED: "BLOCKED: MCU DID NOT CONFIRM ARM",
  NO_VIRTUAL_IMU_TX: "BLOCKED: NO VIRTUAL IMU TX",
  VIRTUAL_IMU_STALE: "BLOCKED: VIRTUAL IMU STALE",
  NO_PILOT_SETPOINT_TX: "BLOCKED: NO PILOT SETPOINT TX",
  PILOT_SETPOINT_STALE: "BLOCKED: PILOT SETPOINT STALE",
  THROTTLE_ABOVE_5_PERCENT: "BLOCKED: THROTTLE > 5%",
  ARM_REQUIRED_AFTER_FAILSAFE: "BLOCKED: DISARM AND RE-ARM AFTER FAILSAFE",
  ESTOP_LATCHED: "ESTOP LATCHED — RESET AT 0% THROTTLE WHILE DISARMED",
  WAITING_FOR_PILOT_OWNER: "BLOCKED: WAITING FOR PILOT OWNER",
};

function renderDiagnostics(link = latestState && latestState.link) {
  const reason = pilotOwner ?
    (link && link.arm_gate_reason || "WAITING_FOR_PILOT_OWNER") : "OBSERVER_ONLY";
  const banner = byId("armBanner");
  banner.textContent = ARM_GATE_LABELS[reason] || `BLOCKED: ${reason.replace(/_/g, " ")}`;
  banner.classList.toggle("ready", reason === "READY_TO_ARM");
  banner.classList.toggle("estop", reason === "ESTOP_LATCHED");
  byId("pilotOwner").textContent = pilotOwner ? "YES" : "NO";
  byId("mcuRxRate").textContent = link && Number.isFinite(link.mcu_rx_hz) ?
    `${link.mcu_rx_hz.toFixed(1)} Hz` : "— Hz";
  byId("armGate").textContent = reason;
  updateEstopResetButton();
}

function updateEstopResetButton() {
  const link = latestState && latestState.link;
  const mcu = latestState && latestState.mcu;
  const latched = Boolean(link && link.mcu_failsafe_latched === true);
  const disarmed = Boolean(link && !link.armed && !(mcu && mcu.armed));
  byId("resetEstopButton").disabled = !(
    pilotOwner && latched && disarmed && axes.throttle === 0
  );
}

function renderSticks() {
  byId("throttleValue").textContent = `${Math.round(axes.throttle * 100)}%`;
  byId("yawValue").textContent = axes.yaw.toFixed(2);
  byId("pitchValue").textContent = axes.pitch.toFixed(2);
  byId("rollValue").textContent = axes.roll.toFixed(2);
  byId("leftKnob").style.left = `${50 + axes.yaw * MAX_STICK_RADIUS * 100}%`;
  byId("leftKnob").style.top =
    `${50 + (0.5 - axes.throttle) * MAX_STICK_RADIUS * 200}%`;
  byId("rightKnob").style.left = `${50 + axes.roll * MAX_STICK_RADIUS * 100}%`;
  byId("rightKnob").style.top = `${50 - axes.pitch * MAX_STICK_RADIUS * 100}%`;
  updateEstopResetButton();
}

function bindSticks() {
  const left = byId("leftStick");
  const right = byId("rightStick");
  left.addEventListener("pointerdown", (event) => {
    if (leftTouch !== null) return;
    event.preventDefault();
    left.setPointerCapture(event.pointerId);
    leftTouch = {
      pointerId: event.pointerId,
      startY: event.clientY,
      startThrottle: axes.throttle,
      rect: left.getBoundingClientRect(),
    };
  });
  left.addEventListener("pointermove", (event) => {
    if (!leftTouch || event.pointerId !== leftTouch.pointerId) return;
    event.preventDefault();
    const height = leftTouch.rect.height * MAX_STICK_RADIUS;
    axes.throttle = clamp(leftTouch.startThrottle -
      (event.clientY - leftTouch.startY) / height, 0, 1);
    axes.yaw = clamp((event.clientX - leftTouch.rect.left - leftTouch.rect.width / 2) /
      (leftTouch.rect.width * MAX_STICK_RADIUS * 2), -1, 1);
    renderSticks();
  });
  const releaseLeft = (event) => {
    if (!leftTouch || event.pointerId !== leftTouch.pointerId) return;
    leftTouch = null;
    axes.yaw = 0;
    renderSticks();
    sendPilotCommand();
  };
  left.addEventListener("pointerup", releaseLeft);
  left.addEventListener("pointercancel", releaseLeft);
  left.addEventListener("lostpointercapture", releaseLeft);

  right.addEventListener("pointerdown", (event) => {
    if (rightTouch !== null) return;
    event.preventDefault();
    right.setPointerCapture(event.pointerId);
    rightTouch = { pointerId: event.pointerId, rect: right.getBoundingClientRect() };
    updateRight(event);
  });
  right.addEventListener("pointermove", (event) => {
    if (!rightTouch || event.pointerId !== rightTouch.pointerId) return;
    event.preventDefault();
    updateRight(event);
  });
  function updateRight(event) {
    const { rect } = rightTouch;
    axes.roll = clamp((event.clientX - rect.left - rect.width / 2) /
      (rect.width * MAX_STICK_RADIUS * 2), -1, 1);
    axes.pitch = clamp(-(event.clientY - rect.top - rect.height / 2) /
      (rect.height * MAX_STICK_RADIUS * 2), -1, 1);
    renderSticks();
  }
  const releaseRight = (event) => {
    if (!rightTouch || event.pointerId !== rightTouch.pointerId) return;
    rightTouch = null;
    axes.roll = 0;
    axes.pitch = 0;
    renderSticks();
    sendPilotCommand();
  };
  right.addEventListener("pointerup", releaseRight);
  right.addEventListener("pointercancel", releaseRight);
  right.addEventListener("lostpointercapture", releaseRight);
}

function sendPilotCommand() {
  if (!socket || socket.readyState !== WebSocket.OPEN || !pilotOwner) return;
  const clientTimestamp = performance.now();
  sequence += 1;
  heartbeatTimes.set(sequence, clientTimestamp);
  if (heartbeatTimes.size > 10) {
    heartbeatTimes.delete(heartbeatTimes.keys().next().value);
  }
  socket.send(JSON.stringify({
    type: "pilot_cmd",
    sequence,
    client_timestamp_ms: clientTimestamp,
    throttle: axes.throttle,
    roll: axes.roll,
    pitch: axes.pitch,
    yaw: axes.yaw,
    arm: axes.arm,
    estop: axes.estop,
  }));
  byId("txSequence").textContent = String(sequence);
}

function updateTelemetry(payload) {
  if (!payload || !payload.link || !payload.simulation) return;
  latestState = payload;
  const { link, mcu, simulation } = payload;
  renderDiagnostics(link);
  const estop = link.failsafe === "ESTOP" ||
    link.mcu_failsafe_latched === true || link.arm_gate_reason === "ESTOP_LATCHED";
  const armed = Boolean(link.armed);
  const mcuFailure = mcu && mcu.failsafe_reason &&
    !["OK", "NOT_ARMED"].includes(mcu.failsafe_reason);
  if (estop || (!armed && mcuFailure) ||
      String(link.failsafe || "").startsWith("ARM_REFUSED")) {
    axes.arm = false;
    byId("armButton").textContent = "HOLD TO ARM";
    byId("armButton").classList.remove("armed");
  }
  const state = byId("flightState");
  state.textContent = estop ? "ESTOP" : armed ? "ARMED" : "DISARMED";
  state.parentElement.classList.toggle("armed", armed);
  state.parentElement.classList.toggle("estop", estop);
  if (estop) axes.arm = false;
  const commands = mcu && Array.isArray(mcu.commands) ? mcu.commands : null;
  byId("motors").textContent = commands ?
    commands.map((value) => Number.isInteger(value) ? value : "—").join(" / ") :
    "— / — / — / —";
  const truth = simulation.ground_truth || simulation;
  byId("altitude").textContent = Number.isFinite(truth.altitude_m) ?
    `${truth.altitude_m.toFixed(2)} m` : "— m";
}

function connect() {
  fetch("/dashboard-config.json", { cache: "no-store" })
    .then((response) => {
      if (!response.ok) throw new Error(`Dashboard config HTTP ${response.status}`);
      return response.json();
    })
    .then(({ websocket_port: port, websocket_url: configuredUrl }) => {
      const url = new URL(configuredUrl || "/ws", window.location.href);
      url.protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
      url.hostname = window.location.hostname;
      if (Number.isInteger(port)) url.port = String(port);
      url.pathname = "/ws";
      url.search = "";
      socket = new WebSocket(url);
      socket.addEventListener("open", () => {
        byId("connection").textContent = "CONNECTED";
        socket.send(JSON.stringify({ type: "pilot_claim" }));
      });
      socket.addEventListener("message", (event) => {
        let message;
        try {
          message = JSON.parse(event.data);
        } catch {
          return;
        }
        if (message.type === "pilot_status") {
          pilotOwner = message.owner === true;
          byId("connection").textContent = pilotOwner ? "CONTROL" : "OBSERVER";
          renderDiagnostics();
          showMessage(pilotOwner ? "Pilot lock granted. Check the area before arming." :
            message.message || "Read-only observer: another tab holds the pilot lock.");
        } else if (message.type === "pilot_ack") {
          const sentAt = heartbeatTimes.get(message.sequence);
          if (Number.isFinite(sentAt)) {
            lastRoundTripMs = Math.max(0, performance.now() - sentAt);
            heartbeatTimes.delete(message.sequence);
            byId("rtt").textContent = `${lastRoundTripMs.toFixed(1)} ms RTT`;
            socket.send(JSON.stringify({
              type: "pilot_rtt",
              sequence: message.sequence,
              rtt_ms: lastRoundTripMs,
            }));
          }
        } else if (message.type === "pilot_result" && !message.ok) {
          showMessage(message.message || "Pilot command rejected.");
        } else if (message.type === "pilot_result" && message.ok &&
            message.message === "ESTOP reset request received.") {
          showMessage("ESTOP reset requested. Waiting for MCU confirmation.");
        } else if (message.type === "simulation_state") {
          updateTelemetry(message.state);
        }
      });
      socket.addEventListener("close", () => {
        pilotOwner = false;
        byId("connection").textContent = "DISCONNECTED";
        byId("rtt").textContent = "— ms RTT";
        showMessage("Controller link lost. The bridge will disarm on heartbeat timeout.");
        renderDiagnostics();
        window.setTimeout(connect, 1000);
      });
      socket.addEventListener("error", () => socket.close());
    })
    .catch((error) => {
      byId("connection").textContent = "DISCONNECTED";
      pilotOwner = false;
      renderDiagnostics();
      showMessage(error.message);
      window.setTimeout(connect, 1500);
    });
}

byId("armButton").addEventListener("pointerdown", (event) => {
  event.preventDefault();
  if (armTimer !== null) return;
  armPointer = event.pointerId;
  byId("armButton").setPointerCapture(event.pointerId);
  byId("armButton").classList.add("pressing");
  showMessage("Keep holding to confirm arm/disarm…");
  armTimer = window.setTimeout(() => {
    armTimer = null;
    byId("armButton").classList.remove("pressing");
    if (!pilotOwner) {
      showMessage("Arm/disarm unavailable: this tab does not hold pilot control.");
      return;
    }
    if (!axes.arm && axes.throttle > 0.05) {
      showMessage("Arming refused: lower throttle to 5% or less first.");
      return;
    }
    axes.arm = !axes.arm;
    byId("armButton").textContent = axes.arm ? "HOLD TO DISARM" : "HOLD TO ARM";
    byId("armButton").classList.toggle("armed", axes.arm);
    showMessage(axes.arm ? "HIL simulation only - verify MCU ARMED state before virtual flight (no ESC outputs)." :
      "Disarm requested.");
    sendPilotCommand();
  }, ARM_HOLD_MS);
});
function cancelArmHold(event) {
  if (armPointer !== null && event.pointerId !== armPointer) return;
  if (armTimer !== null) window.clearTimeout(armTimer);
  armTimer = null;
  armPointer = null;
  byId("armButton").classList.remove("pressing");
}
byId("armButton").addEventListener("pointerup", cancelArmHold);
byId("armButton").addEventListener("pointercancel", cancelArmHold);
byId("armButton").addEventListener("lostpointercapture", cancelArmHold);
byId("throttleCut").addEventListener("pointerdown", (event) => {
  event.preventDefault();
  axes.throttle = 0;
  renderSticks();
  showMessage("Throttle set to 0%.");
  sendPilotCommand();
});
byId("estopButton").addEventListener("pointerdown", (event) => {
  event.preventDefault();
  axes.estop = true;
  axes.arm = false;
  axes.throttle = 0;
  byId("armButton").textContent = "HOLD TO ARM";
  byId("armButton").classList.remove("armed");
  renderSticks();
  showMessage("ESTOP sent. Reset is required at the HIL bridge.");
  sendPilotCommand();
  axes.estop = false;
});

byId("resetEstopButton").addEventListener("click", (event) => {
  event.preventDefault();
  const link = latestState && latestState.link;
  const mcu = latestState && latestState.mcu;
  if (!pilotOwner || !socket || socket.readyState !== WebSocket.OPEN) {
    showMessage("ESTOP reset unavailable: this tab must hold pilot control.");
    return;
  }
  if (axes.throttle !== 0 || !link || link.armed || (mcu && mcu.armed)) {
    showMessage("ESTOP reset refused: set throttle to 0% and disarm first.");
    return;
  }
  if (!link || link.mcu_failsafe_latched !== true) {
    showMessage("ESTOP reset unavailable: MCU ESTOP is not confirmed latched.");
    return;
  }
  socket.send(JSON.stringify({ type: "pilot_reset" }));
});

heartbeatWorkerUrl = URL.createObjectURL(new Blob([
  `setInterval(() => postMessage("tick"), ${HEARTBEAT_MS});`,
], { type: "application/javascript" }));
const heartbeatWorker = new Worker(heartbeatWorkerUrl);
heartbeatWorker.addEventListener("message", (event) => {
  if (event.data === "tick") {
    sendPilotCommand();
  }
});
heartbeatWorker.addEventListener("error", () => {
  showMessage("Heartbeat worker failed. The bridge will disarm on timeout.");
  if (socket) socket.close();
});
window.addEventListener("pagehide", () => {
  heartbeatWorker.terminate();
  if (heartbeatWorkerUrl !== null) URL.revokeObjectURL(heartbeatWorkerUrl);
});

document.addEventListener("contextmenu", (event) => event.preventDefault());
document.addEventListener("gesturestart", (event) => event.preventDefault());
document.addEventListener("selectstart", (event) => event.preventDefault());
bindSticks();
renderSticks();
renderDiagnostics();
connect();
