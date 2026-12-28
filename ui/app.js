const $ = id => document.getElementById(id);
const fmt = (value, unit = "") => Number.isFinite(value) ? `${value.toFixed(2)}${unit}` : "—";
const esc = value => String(value ?? "—").replace(/[&<>"]/g, ch => ({"&":"&amp;", "<":"&lt;", ">":"&gt;", '"':"&quot;"}[ch]));
const sides = ["left", "right"];
const timeOf = timestamp => new Date(timestamp).toLocaleTimeString("zh-CN", {hour12:false});

function liveMotor(arm, id) {
  return arm?.connected && arm.joints?.find(motor => motor.id === id && Number.isInteger(motor.status_code)) || null;
}

function statusClass(motor) {
  if (!motor) return "offline";
  if (motor.fault || motor.status_code > 1) return "bad";
  return motor.status_code === 0 ? "warn" : "good";
}

function statusLabel(motor) {
  if (!motor) return "无反馈";
  if (motor.status_code === 0) return "未使能";
  if (motor.status_code === 1) return "已使能";
  return motor.status || "故障";
}

let lastModelFrame = null;
function renderModel(arms, model = {}) {
  $("model-source").textContent = model.assembled ? "R680 · Lift 600 · V5 右指" : model.source || "";
  $("model-image").classList.toggle("assembled", Boolean(model.assembled));
  const liveJoints = sides.reduce((sum, side) => sum + (arms[side]?.connected ?
    arms[side].joints.filter(motor => motor.id <= 7 && Number.isFinite(motor.position_rad) && Number.isInteger(motor.status_code)).length : 0), 0);
  $("model-pose-source").textContent = liveJoints === 14 ? "双臂实时反馈" :
    liveJoints ? `${liveJoints}/14 关节有反馈` : "参考姿态 · 无实时反馈";
  $("model-joints").innerHTML = sides.map(side => {
    const chips = Array.from({length: 8}, (_, index) => {
      const motor = liveMotor(arms[side], index + 1);
      const label = index === 7 ? "夹爪" : `J${index + 1}`;
      const angle = fmt(motor?.position_rad);
      const tooltip = motor ? `${label} · ${angle} rad · ${statusLabel(motor)}` : `${label} · 无实时反馈`;
      return `<span class="mesh-chip ${statusClass(motor)}" title="${esc(tooltip)}">${label}<small>${angle}</small></span>`;
    }).join("");
    return `<div class="model-side"><b>${side === "left" ? "左臂" : "右臂"}</b>${chips}</div>`;
  }).join("");
  const detail = $("model-detail");
  detail.textContent = model.assembled ? (arms.right?.remote ? "Jetson 实测关节 · 底盘、升降及未标定指间距为参考位" : "底盘、升降为参考位，V5 指间距按标定开度示意") :
    model.load_error ? "整机模型不可用，显示双臂模型" : "";
  detail.hidden = !detail.textContent;
  if (!model.mesh_rendered || model.error) {
    $("model-placeholder").textContent = model.error ? "模型暂不可用" : "模型加载中";
    $("model-placeholder").hidden = false;
    $("model-image").hidden = true;
    lastModelFrame = null;
  } else if (model.updated_ms !== lastModelFrame) {
    $("model-image").src = `/model.jpg?t=${model.updated_ms}`;
    lastModelFrame = model.updated_ms;
  }
}

function renderRows(side, arm = {}) {
  const target = $(`${side}-rows`);
  const motors = Array.from({length:8}, (_, index) => liveMotor(arm, index + 1));
  const header = '<div class="joint-row header"><span>关节</span><span>位置</span><span>速度</span><span>力矩</span><span>温度</span><span>状态</span></div>';
  const rows = motors.map((motor, index) => {
    const label = index === 7 ? "夹爪" : `J${index + 1}`;
    return `<div class="joint-row"><span class="joint-id">${label}</span><span class="value">${fmt(motor?.position_rad, " rad")}</span><span class="value">${fmt(motor?.velocity_rad_s, " rad/s")}</span><span class="value">${fmt(motor?.torque_nm, " Nm")}</span><span class="temp">${fmt(motor?.temperature_mos_c, "°")}</span><span class="state ${statusClass(motor)}">${esc(statusLabel(motor))}</span></div>`;
  });
  const motorCount = motors.filter(Boolean).length;
  const faultCount = motors.filter(motor => statusClass(motor) === "bad").length;
  target.innerHTML = header + (motorCount ? rows.join("") :
    `<div class="joint-empty">等待${side === "left" ? "左臂" : "右臂"}电机反馈</div>`);
  $(`${side}-state`).textContent = faultCount ? `${faultCount} 故障` : motorCount === 8 ? "在线" : motorCount ? `${motorCount}/8 有反馈` : "无反馈";
  $(`${side}-state`).className = `state ${faultCount ? "bad" : motorCount === 8 ? "good" : motorCount ? "warn" : "offline"}`;
  $(`${side}-meta`).textContent = (arm.interface?.toUpperCase() || "CAN —") + (arm.remote && !arm.mapping_verified ? " · 左右待核实" : "");
  return {motorCount, faultCount};
}

function renderCamera(side, camera = {}) {
  const prefix = `cam-${side}`;
  $(`${prefix}-image`).classList.toggle("rotate-180", side === "right");
  const online = Boolean(camera.connected);
  $(`${prefix}-device`).textContent = online ? camera.device || camera.model : "设备未连接";
  $(`${prefix}-fps`).textContent = `${online && camera.fps > 0 ? camera.fps.toFixed(1) : "—"} FPS`;
  $(`${prefix}-res`).textContent = online && camera.width && camera.height ? `${camera.width} × ${camera.height}` : "— × —";
  $(`${prefix}-drop`).textContent = camera.transport === "SSH" && online ? `帧号 ${camera.sequence}` : `读取失败 ${online ? camera.dropped ?? "—" : "—"}`;
  $(`${prefix}-usb`).textContent = camera.usb_speed_mbps ? `USB ${camera.usb_speed_mbps} Mbps` : "USB · UVC";
  updatePreview($(`${prefix}-image`), side, online && !experiment.isActive());
  return online;
}

function countSummary(id, count, total) {
  $(id).innerHTML = `${count}<span class="denominator"> / ${total}</span>`;
}

function render(data, available = true) {
  const arms = data.arms || {};
  liveBase.render(data.live_base || {phase:"offline", note:"真机会话服务未连接", missing:[]});
  liveBase.timing(data.cameras, data.live_base);
  liveBase.renderCapture(data.calibration_capture, data.cameras?.fixed1?.connected && data.cameras?.fixed2?.connected, data.cameras?.evk4?.connected);
  experiment.update(data.cameras || {}, available);
  window.gripTelemetry = Object.fromEntries(sides.map(side => [side, liveMotor(arms[side], 8)?.position_rad ?? null]));
  window.armTelemetry = sides.flatMap(side => Array.from({length:7}, (_, i) => liveMotor(arms[side], i + 1)?.position_rad ?? null));
  const rows = sides.map((side, i) => {
    const label = $("slider-bus-" + i);
    if (label) label.textContent = arms[side]?.interface?.toUpperCase() || "—";
    return renderRows(side, arms[side]);
  });
  if (!experiment.isActive()) renderModel(arms, data.model);
  const motorCount = rows.reduce((sum, row) => sum + row.motorCount, 0);
  const faults = rows.reduce((sum, row) => sum + row.faultCount, 0);
  const cameraCount = sides.filter(side => renderCamera(side, data.cameras?.[side])).length;
  const buses = Object.values(data.can || {}).filter(bus => ["live read-only 0xCC","Base CAN feedback","Jetson ROS 2 + passive CAN"].includes(bus.source) &&
    Number.isFinite(bus.updated_ms) && data.timestamp_ms - bus.updated_ms < (data.remote_monitor ? 800 : 6000));
  const canCount = buses.filter(bus => bus.up).length;
  countSummary("can-summary", available ? canCount : "—", 2);
  countSummary("motor-summary", available ? motorCount : "—", 16);
  countSummary("camera-summary", available ? cameraCount : "—", 2);
  $("can-detail").textContent = data.remote_monitor ? (canCount ? "工控机 · 只读 CAN FD" : "工控机 · 等待通道") : canCount ? "CAN FD 接口在线" : "等待 CAN FD 接口";
  $("can-detail").title = Object.values(data.can || {}).map(x => x.error).filter(Boolean).join(" / ");
  $("motor-detail").textContent = motorCount ? "已收到状态帧" : "等待电机状态帧";
  $("camera-detail").textContent = data.remote_monitor ? (data.cameras?.right?.connected ? "右腕 · Jetson RGB" : "右腕 · 等待视频") : cameraCount ? "UVC 视频流在线" : "等待 UVC 视频流";
  $("fault-summary").textContent = faults || motorCount === 16 ? String(faults) : "—";
  $("fault-summary").className = faults ? "danger" : motorCount === 16 ? "safe-number" : "";
  $("fault-detail").textContent = faults ? "已报告电机故障" : motorCount === 16 ? "未检测到故障" :
    motorCount ? "部分电机无反馈" : "等待电机反馈";
  $("summary-note").textContent = !available ? "监控服务未连接" : faults ? `${faults} 个电机报告故障` :
    motorCount === 16 && cameraCount === 2 ? "双臂与相机在线" :
    data.remote_monitor && motorCount === 16 && data.cameras?.right?.connected ? "双臂与右腕在线" :
    !motorCount && !cameraCount ? "等待硬件反馈" : "部分设备在线";
  $("summary-note").dataset.status = faults ? "bad" : motorCount === 16 && (cameraCount === 2 || (data.remote_monitor && data.cameras?.right?.connected)) ? "good" : "";
  $("vision-state").textContent = cameraCount ? `${cameraCount}/2 在线` : "未连接";
  $("vision-state").className = `state-chip ${cameraCount === 2 ? "online" : cameraCount ? "warning" : "offline"}`;
  const feedbackTimes = sides.filter(side => arms[side]?.connected).map(side => data.can?.[arms[side].interface]?.updated_ms).filter(Number.isFinite);
  $("telemetry-updated").textContent = feedbackTimes.length ? `最近反馈 ${timeOf(Math.max(...feedbackTimes))}` : "等待关节反馈";
}

async function refresh() {
  let delay = 1000;
  try {
    const response = await fetch("/api/state", {cache:"no-store", signal:AbortSignal.timeout(3500)});
    if (!response.ok) throw new Error(`HTTP ${response.status}`);
    const data = await response.json();
    if (data.remote_monitor) delay = 250;
    render(data);
  } catch {
    render({model:{error:"unavailable"}}, false);
  }
  setTimeout(refresh, delay);
}

function tick() { $("clock").textContent = timeOf(Date.now()); }

const experimentLink = document.querySelector('.section-nav a[href="#experiment"]');
const navLinks = Array.from(document.querySelectorAll(".section-nav a")).filter(link => link !== experimentLink);
const topbar = document.querySelector(".topbar");
function markSection() {
  if (experiment.isActive()) {
    experimentLink.setAttribute("aria-current", "location");
    navLinks.forEach(link => link.removeAttribute("aria-current"));
    return;
  }
  experimentLink.removeAttribute("aria-current");
  const threshold = topbar.getBoundingClientRect().bottom + 16;
  let active = navLinks[0];
  for (const link of navLinks) {
    if (document.getElementById(link.hash.slice(1)).getBoundingClientRect().top <= threshold) active = link;
  }
  if (window.scrollY > 0 && window.innerHeight + window.scrollY >= document.documentElement.scrollHeight - 2)
    active = navLinks[navLinks.length - 1];
  for (const link of navLinks) {
    if (link === active) link.setAttribute("aria-current", "location");
    else link.removeAttribute("aria-current");
  }
}
window.addEventListener("scroll", markSection, {passive:true});
window.addEventListener("resize", markSection);
window.addEventListener("hashchange", markSection);
markSection();

$("model-image").addEventListener("load", () => {
  if (lastModelFrame === null) return;
  $("model-placeholder").hidden = true;
  $("model-image").hidden = false;
});
$("model-image").addEventListener("error", () => {
  lastModelFrame = null;
  $("model-image").hidden = true;
  $("model-placeholder").hidden = false;
  $("model-placeholder").textContent = "模型暂不可用";
});
for (const side of sides) {
  const image = $(`cam-${side}-image`);
  image.addEventListener("error", () => {
    image.removeAttribute("src");
    image.hidden = true;
    $(`cam-${side}-placeholder`).hidden = false;
    image.closest(".camera-view").querySelector("em").hidden = true;
  });
}
tick();
setInterval(tick, 1000);
refresh();
