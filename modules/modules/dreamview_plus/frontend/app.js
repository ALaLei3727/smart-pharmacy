"use strict";

const $ = (id) => document.getElementById(id);
const canvas = $("map-canvas");
const context = canvas.getContext("2d");
const mapImage = new Image();
const colors = { plan: "#63dcd9", local: "#abdf83", trace: "#f4b969" };
const view = { zoom: 1, x: 0, y: 0 };
let state = {};
let revision = null;
let mapKey = "";
let logKey = "";
let picking = null;
let drag = null;
let width = 0;
let height = 0;
let commandPending = false;
let cameraObjectUrl = null;
let connectionOk = false;
let lastCommandError = "";
let pickRevision = null;
let keyboardSession = null;
const heldKeys = new Set();
const stationNames = {
  START: "起点 START", QR1: "二维码 QR1", C: "取样区 C", A: "取样区 A", B: "取样区 B",
  QR2: "二维码 QR2", LAB1: "化验区 1", LAB2: "化验区 2", LAB3: "化验区 3", LAB4: "化验区 4"
};
$("station").replaceChildren(...Object.entries(stationNames).map(([id, label]) => new Option(label, id)));

function fit() {
  view.zoom = 1;
  view.x = view.y = 0;
  draw();
}

function geometry() {
  if (!state.map) return null;
  const {width: columns, height: rows} = state.map;
  const scale = Math.min((width - 42) / columns, (height - 70) / rows) * view.zoom;
  return {scale, x: (width - columns * scale) / 2 + view.x,
    y: (height - rows * scale) / 2 + view.y};
}

function screen([x, y], g) {
  const {origin, resolution, height: rows} = state.map;
  const dx = x - origin[0], dy = y - origin[1];
  const c = Math.cos(origin[2]), s = Math.sin(origin[2]);
  return [g.x + (c * dx + s * dy) / resolution * g.scale,
    g.y + (rows - (-s * dx + c * dy) / resolution) * g.scale];
}

function world(x, y, g) {
  const {origin, resolution, height: rows, width: columns} = state.map;
  const px = (x - g.x) / g.scale, py = rows - (y - g.y) / g.scale;
  if (px < 0 || px >= columns || py < 0 || py >= rows) return null;
  const c = Math.cos(origin[2]), s = Math.sin(origin[2]);
  return [origin[0] + resolution * (c * px - s * py),
    origin[1] + resolution * (s * px + c * py)];
}

function draw() {
  context.fillStyle = "#20262b";
  context.fillRect(0, 0, width, height);
  context.fillStyle = "#405058";
  for (let y = 12; y < height; y += 24) {
    for (let x = 12; x < width; x += 24) context.fillRect(x, y, 1, 1);
  }
  const g = geometry();
  if (!g) {
    context.font = "14px system-ui";
    context.fillStyle = "#a1abb5";
    context.textAlign = "center";
    context.fillText("等待地图数据", width / 2, height / 2);
    return;
  }
  const {width: columns, height: rows} = state.map;
  if (mapImage.complete && mapImage.naturalWidth) {
    context.imageSmoothingEnabled = false;
    context.drawImage(mapImage, g.x, g.y, columns * g.scale, rows * g.scale);
  }
  for (const name of ["plan", "local", "trace"]) {
    const points = state[name];
    if (!points || points.length < 2) continue;
    context.beginPath();
    points.forEach((point, index) => {
      const xy = screen(point, g);
      if (index === 0) context.moveTo(...xy);
      else context.lineTo(...xy);
    });
    context.lineJoin = "round";
    context.lineCap = "round";
    context.setLineDash(name === "local" ? [4, 5] : []);
    context.strokeStyle = "#182126";
    context.lineWidth = name === "plan" ? 6 : 4;
    context.stroke();
    context.strokeStyle = colors[name];
    context.lineWidth = name === "plan" ? 3 : 2;
    context.stroke();
    context.setLineDash([]);
  }
  for (const [name, point] of Object.entries(state.waypoints || {})) {
    const [x, y] = screen(point, g);
    const active = $("station").value === name;
    context.beginPath();
    context.arc(x, y, active ? 5 : 4, 0, Math.PI * 2);
    context.fillStyle = active ? "#fce194" : "#e8eef3";
    context.strokeStyle = "#172126";
    context.lineWidth = 2;
    context.fill();
    context.stroke();
    context.font = active ? "bold 12px system-ui" : "11px system-ui";
    context.textAlign = "left";
    context.lineWidth = 3;
    context.strokeText(name, x + 7, y - 6);
    context.fillText(name, x + 7, y - 6);
  }
  for (const [point, color, length] of [[state.goal, "#ecf9fa", 10], [state.pose, "#6fe3bd", 14]]) {
    if (!point) continue;
    const [x, y] = screen(point, g);
    context.save();
    context.translate(x, y);
    context.rotate(state.map.origin[2] - point[2]);
    context.beginPath();
    context.moveTo(length, 0);
    context.lineTo(-length * .62, -length * .56);
    context.lineTo(-length * .36, 0);
    context.lineTo(-length * .62, length * .56);
    context.closePath();
    context.lineWidth = 2;
    context.fillStyle = color;
    context.strokeStyle = "#183335";
    context.fill();
    context.stroke();
    context.restore();
  }
}

new ResizeObserver(() => {
  width = canvas.clientWidth;
  height = canvas.clientHeight;
  const ratio = window.devicePixelRatio || 1;
  canvas.width = width * ratio;
  canvas.height = height * ratio;
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  draw();
}).observe(canvas);

mapImage.addEventListener("load", draw);
const mapCoordinates = (x, y) => `X ${x.toFixed(3)} / Y ${y.toFixed(3)}`;
const pointer = (event) => {
  const rect = canvas.getBoundingClientRect();
  return [event.clientX - rect.left, event.clientY - rect.top];
};

function choose(mode) {
  picking = picking === mode ? null : mode;
  pickRevision = picking ? state.map?.revision : null;
  canvas.classList.toggle("picking", Boolean(picking));
  $("initial").setAttribute("aria-pressed", String(picking === "initial_pose"));
  $("goal").setAttribute("aria-pressed", String(picking === "goal"));
  $("mark-map").setAttribute("aria-pressed", String(picking === "mark_map"));
  $("pick-status").hidden = !picking;
  $("pick-status").textContent = {
    goal: "选目标点", initial_pose: "设初始位姿", mark_map: `标记 ${$("station").value}`
  }[picking] || "";
}

canvas.addEventListener("pointerdown", (event) => {
  if (event.button !== 0 || !state.map) return;
  drag = { pointerId: event.pointerId, start: pointer(event), x: view.x, y: view.y };
  canvas.setPointerCapture(event.pointerId);
});
canvas.addEventListener("pointermove", (event) => {
  const g = geometry();
  if (!g) return;
  const [x, y] = pointer(event);
  const xy = world(x, y, g);
  $("cursor").textContent = xy ? mapCoordinates(...xy) : "X -- / Y --";
  if (drag?.pointerId === event.pointerId && !picking) {
    view.x = drag.x + x - drag.start[0];
    view.y = drag.y + y - drag.start[1];
    draw();
  }
});
canvas.addEventListener("pointerup", (event) => {
  if (drag?.pointerId !== event.pointerId) return;
  drag = null;
  const g = geometry();
  if (!g || !picking) return;
  const xy = world(...pointer(event), g);
  const heading = $("heading");
  if (!xy || !heading.checkValidity()) return;
  const action = picking;
  const mapRevision = pickRevision;
  choose(null);
  $("coordinates").textContent = mapCoordinates(...xy);
  const coordinates = {x: xy[0], y: xy[1], yaw: Number(heading.value) * Math.PI / 180};
  if (action === "mark_map") {
    command("save_waypoint", {...coordinates, name: $("station").value, source: "map", map_revision: mapRevision});
  } else {
    command(action, coordinates);
  }
});
canvas.addEventListener("pointercancel", () => { drag = null; });

function zoom(value, x = width / 2, y = height / 2) {
  const previous = view.zoom;
  view.zoom = Math.max(.5, Math.min(10, view.zoom * value));
  const factor = view.zoom / previous;
  view.x = x - width / 2 - (x - width / 2 - view.x) * factor;
  view.y = y - height / 2 - (y - height / 2 - view.y) * factor;
  draw();
}
canvas.addEventListener("wheel", (event) => {
  event.preventDefault();
  zoom(event.deltaY < 0 ? 1.15 : 1 / 1.15, ...pointer(event));
}, {passive: false});

async function command(action, payload = {}) {
  if (commandPending) return;
  commandPending = true;
  lastCommandError = "";
  try {
    const response = await fetch("/api/command", {
      method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({action, ...payload}), signal: AbortSignal.timeout(3000)
    });
    if (!response.ok) throw new Error(`请求失败 (${response.status})`);
  } catch (error) {
    lastCommandError = error.message;
    $("status").textContent = lastCommandError;
  } finally {
    commandPending = false;
  }
}

function renderKeyboard() {
  const active = keyboardSession?.active === true;
  const available = connectionOk && !state.read_only && state.keyboard_available;
  $("keyboard-toggle").disabled = (!available && !active) || keyboardSession?.active === false;
  $("keyboard-toggle").setAttribute("aria-pressed", String(active));
  $("keyboard-stop").disabled = !active;
  $("keyboard-status").textContent = active
    ? state.keyboard_paused ? "已停车，请松键后重按" : "已接管"
    : state.keyboard_active ? "已被接管" : available ? "待接管" : state.keyboard_reason || "不可用";
  document.querySelectorAll(".key-states kbd").forEach((key) =>
    key.classList.toggle("held", heldKeys.has(key.dataset.key)));
}

async function keyboardPacket(session, action, keys = "") {
  const response = await fetch("/api/keyboard", {
    method: "POST", headers: {"Content-Type": "application/json"}, keepalive: true,
    signal: AbortSignal.timeout(320),
    body: JSON.stringify({action, keys, token: session.token, sequence: session.sequence++})
  });
  return response.status;
}

function releaseKeyboard() {
  const session = keyboardSession;
  keyboardSession = null;
  heldKeys.clear();
  renderKeyboard();
  if (session) keyboardPacket(session, "disable").catch(() => {});
}

async function sendKeys() {
  const session = keyboardSession;
  if (!session?.active) return;
  try {
    const status = await keyboardPacket(session, "keys", [...heldKeys].join(""));
    if ([400, 403, 409].includes(status) && session === keyboardSession) releaseKeyboard();
  } catch {
    // The next heartbeat can recover a dropped request. The vehicle enforces both deadlines.
  }
}

$("keyboard-toggle").onclick = async () => {
  if (keyboardSession) return releaseKeyboard();
  const random = crypto.getRandomValues(new Uint8Array(18));
  const token = Array.from(random, (byte) => byte.toString(16).padStart(2, "0")).join("");
  const session = {token, sequence: 0, active: false};
  keyboardSession = session;
  choose(null);
  renderKeyboard();
  let accepted = false;
  try {
    accepted = await keyboardPacket(session, "enable") === 202;
  } catch {
    accepted = false;
  }
  if (keyboardSession !== session) {
    if (accepted) keyboardPacket(session, "disable").catch(() => {});
    return;
  }
  if (!accepted || !document.hasFocus() || document.hidden) return releaseKeyboard();
  session.active = true;
  renderKeyboard();
  sendKeys();
};

function stopFromKeyboard() {
  heldKeys.clear();
  renderKeyboard();
  sendKeys();
}
$("keyboard-stop").onclick = stopFromKeyboard;

function editable(target) {
  return target instanceof Element && (target.matches("input, select, textarea") || target.isContentEditable);
}
window.addEventListener("keydown", (event) => {
  if (!keyboardSession?.active || editable(event.target) || event.altKey || event.ctrlKey || event.metaKey) return;
  const key = event.key.toLowerCase();
  if (key === "escape") {
    event.preventDefault();
    releaseKeyboard();
  } else if (key === " " || key === "x") {
    event.preventDefault();
    stopFromKeyboard();
  } else if (["w", "a", "s", "d"].includes(key)) {
    event.preventDefault();
    if (event.repeat || heldKeys.has(key)) return;
    heldKeys.add(key);
    renderKeyboard();
    sendKeys();
  }
});
window.addEventListener("keyup", (event) => {
  if (!heldKeys.delete(event.key.toLowerCase())) return;
  event.preventDefault();
  renderKeyboard();
  sendKeys();
});
window.addEventListener("blur", releaseKeyboard);
window.addEventListener("pagehide", releaseKeyboard);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseKeyboard(); });
document.addEventListener("focusin", (event) => {
  if (heldKeys.size && editable(event.target)) stopFromKeyboard();
});
setInterval(() => {
  if (!keyboardSession?.active) return;
  if (!document.hasFocus() || document.hidden) releaseKeyboard();
  else sendKeys();
}, 85);

$("initial").onclick = () => choose("initial_pose");
$("goal").onclick = () => choose("goal");
$("mark-map").onclick = () => choose("mark_map");
$("mark-vehicle").onclick = () => {
  choose(null);
  command("save_waypoint", {name: $("station").value, source: "vehicle", map_revision: state.map?.revision});
};
$("station").onchange = () => {
  choose(null);
  stationPose();
  draw();
};
$("select-map").onclick = () => {
  releaseKeyboard();
  command("select_map", {name: $("maps").value});
};
$("mapping").onclick = () => {
  releaseKeyboard();
  command(state.mode === "mapping" ? "finish_mapping" : "start_mapping");
};
$("save-form").onsubmit = (event) => {
  event.preventDefault();
  releaseKeyboard();
  command("save_map", {name: $("map-name").value.trim()});
};
$("drive").onclick = () => command("drive");
$("start-mission").onclick = () => command("start_mission");
$("cancel").onclick = () => command("cancel");
$("clear").onclick = () => command("clear_trace");
$("zoom-in").onclick = () => zoom(1.25);
$("zoom-out").onclick = () => zoom(.8);
$("fit").onclick = fit;

function logs() {
  const level = $("log-level").value;
  const rows = (state.logs || []).filter((entry) => !level || entry.level === level);
  const key = JSON.stringify([level, rows]);
  if (key === logKey) return;
  logKey = key;
  const fragment = document.createDocumentFragment();
  for (const entry of rows.slice().reverse()) {
    const row = document.createElement("tr");
    row.insertCell().textContent = entry.time;
    const severity = row.insertCell();
    severity.textContent = entry.level;
    severity.className = entry.level;
    const event = row.insertCell();
    const source = document.createElement("span");
    source.textContent = entry.source;
    event.append(source, document.createTextNode(entry.message));
    fragment.append(row);
  }
  $("logs").replaceChildren(fragment);
}
$("log-level").onchange = logs;

function controls() {
  const mapping = state.mode === "mapping";
  const navigation = state.mode === "navigation" || state.mode === "demo";
  const operator = connectionOk && !state.read_only;
  const idle = operator && !state.pending && !state.job;
  const manual = keyboardSession?.active || state.keyboard_active;
  const maps = $("maps");
  const key = JSON.stringify([state.maps, state.selected]);
  if (mapKey !== key) {
    mapKey = key;
    maps.replaceChildren(...(state.maps || []).map((map) =>
      new Option(map === "competition" ? "竞赛场地" : map, map, false, map === state.selected)));
  }
  maps.disabled = !idle || !state.managed;
  $("select-map").disabled = maps.disabled;
  $("mapping").disabled = !idle || !state.managed;
  $("mapping").lastChild.textContent = mapping ? "返回导航" : "开始建图";
  $("save-form").hidden = !mapping;
  $("save-map").disabled = !idle || !state.can_save;
  $("initial").disabled = !idle || manual || !navigation || !state.map || !state.managed;
  $("goal").disabled = !idle || manual || !state.ready;
  $("mark-map").disabled = !idle || !state.can_mark;
  $("mark-vehicle").disabled = !idle || !state.can_capture;
  $("station").disabled = !connectionOk || !state.map || !state.managed;
  $("drive").disabled = !operator || manual || !state.can_drive;
  $("start-mission").disabled = !idle || manual || !state.can_start_mission;
  renderKeyboard();
  $("cancel").disabled = !operator || (!state.pending && !state.goal);
  $("clear").disabled = !operator || !state.trace?.length;
  if ((picking === "initial_pose" && $("initial").disabled) ||
      (picking === "goal" && $("goal").disabled) ||
      (picking === "mark_map" && ($("mark-map").disabled || pickRevision !== state.map?.revision))) {
    choose(null);
  }
}

function stationPose() {
  const pose = state.waypoints?.[$("station").value];
  $("station-pose").textContent = pose
    ? `${mapCoordinates(...pose)} · ${(pose[2] * 180 / Math.PI).toFixed(1)}°`
    : "未标记";
}

function render() {
  $("connection").classList.toggle("connected", connectionOk);
  $("connection").lastChild.textContent = connectionOk ? "已连接" : "未连接";
  const modes = {demo: "本地演示", monitor: "只读监看", mapping: "建图",
    navigation: state.live ? "实车导航" : "导航预览"};
  $("mode").textContent = state.read_only ? "局域网观测" : modes[state.mode] || "等待连接";
  $("status").textContent = connectionOk ? lastCommandError || state.status : "工作台连接中断";
  $("task-state").textContent = state.task?.state
    ? `任务 ${state.task.state} · ${state.task.target || state.task.position}` : "ROS 2 · NAV2";
  $("camera-topic").textContent = state.camera_topic || "/camera/image_raw";
  $("localization").textContent = state.pose ? "已定位" : "未定位";
  $("scan").textContent = state.scan ? "在线" : "无数据";
  $("speed").firstChild.textContent = (state.speed == null ? "--" : state.speed.toFixed(2)) + " ";
  $("pose-heading").textContent = state.pose ? `${Math.round(state.pose[2] * 180 / Math.PI)}°` : "--";
  $("resolution").textContent = state.map ? `${state.map.resolution.toFixed(3)} m/px` : "-- m/px";
  if (state.map?.revision !== revision) {
    const hadMap = revision != null;
    revision = state.map?.revision;
    if (state.map) {
      mapImage.src = `/api/map?v=${revision}`;
      if (!hadMap) fit();
    } else {
      mapImage.removeAttribute("src");
    }
  }
  controls();
  stationPose();
  logs();
  draw();
}

async function update() {
  try {
    const response = await fetch("/api/state", {signal: AbortSignal.timeout(3000)});
    if (!response.ok) throw new Error("telemetry");
    state = await response.json();
    connectionOk = true;
  } catch {
    connectionOk = false;
  }
  render();
  setTimeout(update, 250);
}

$("camera-toggle").onclick = () => command("set_camera", {enabled: !state.camera_enabled});

async function updateCamera() {
  const image = $("camera");
  const toggle = $("camera-toggle");
  const enabled = state.camera_enabled === true;
  toggle.disabled = !connectionOk || state.read_only || !state.camera_supported || state.camera_stopping;
  toggle.setAttribute("aria-pressed", String(enabled));
  toggle.lastChild.textContent = enabled ? "关闭相机" : "开启相机";
  let active = false;
  if (connectionOk && enabled && state.camera) {
    try {
      const response = await fetch("/api/camera", {signal: AbortSignal.timeout(2000)});
      if (response.ok) {
        const frame = await response.blob();
        if (state.camera_enabled) {
          const next = URL.createObjectURL(frame);
          image.src = next;
          if (cameraObjectUrl) URL.revokeObjectURL(cameraObjectUrl);
          cameraObjectUrl = next;
          active = true;
        }
      }
    } catch {
      active = false;
    }
  }
  if (!active && cameraObjectUrl) {
    URL.revokeObjectURL(cameraObjectUrl);
    cameraObjectUrl = null;
  }
  image.hidden = !active;
  $("camera-empty").hidden = active;
  $("camera-message").textContent = state.camera_error || (enabled ? "等待相机画面" : "相机已关闭");
  $("camera-state").textContent = active ? "实时" : state.camera_stopping ? "关闭中" :
    state.camera_error || (enabled ? "等待画面" : "已关闭");
  setTimeout(updateCamera, active ? 125 : 250);
}

update();
updateCamera();
