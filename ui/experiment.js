// Both workspace views share the right wrist capture worker. Subscribe only
// the visible <img>, so a single browser never opens the same feed twice.
function updatePreview(image, cameraKey, subscribe) {
  if (subscribe && !image.hasAttribute("src")) image.src = "/stream?camera=" + cameraKey;
  if (!subscribe && image.hasAttribute("src")) image.removeAttribute("src");
  const visible = subscribe && image.naturalWidth > 0;
  const view = image.closest(".camera-view");
  image.hidden = !visible;
  view.querySelector(".camera-placeholder").hidden = visible;
  view.querySelector("em").hidden = !visible;
  return visible;
}

const experiment = (() => {
  const page = document.getElementById("experiment");
  const views = [
    ["fixed1", "固定观测 1", "外部 RGB"],
    ["fixed2", "固定观测 2", "外部 RGB"],
    ["right", "右臂腕部", "右腕 RGB"],
    ["evk4", "EVK4 侧视", "事件相机"]
  ];
  const cards = new Map();
  const template = document.getElementById("experiment-camera");
  const container = document.getElementById("experiment-cameras");

  for (const [key, title, fallbackModel] of views) {
    const card = template.content.firstElementChild.cloneNode(true);
    const fields = Object.fromEntries(
      Array.from(card.querySelectorAll("[data-field]"), node => [node.dataset.field, node])
    );
    const image = card.querySelector("img");
    image.alt = title + (key === "evk4" ? "事件累积画面" : "彩色画面");
    if (key === "right") image.classList.add("rotate-180");
    image.addEventListener("error", () => updatePreview(image, key, false));
    card.classList.toggle("event-camera", key === "evk4");
    fields.title.textContent = title;
    fields.model.textContent = fallbackModel;
    if (key === "evk4") {
      fields["rate-label"].textContent = "事件率";
      fields["aux-label"].textContent = "事件时间窗";
    }
    container.append(card);
    cards.set(key, {image, fields, fallbackModel});
  }

  function fillMetrics(list, rows) {
    const fragment = document.createDocumentFragment();
    for (const [name, value] of rows) {
      const row = document.createElement("div");
      const label = document.createElement("dt");
      const reading = document.createElement("dd");
      label.textContent = name;
      reading.textContent = value;
      row.append(label, reading);
      fragment.append(row);
    }
    list.replaceChildren(fragment);
  }

  function eventRate(rate) {
    if (!Number.isFinite(rate)) return "—";
    if (rate >= 1e6) return (rate / 1e6).toFixed(2) + " M ev/s";
    if (rate >= 1e3) return (rate / 1e3).toFixed(1) + " k ev/s";
    return Math.round(rate) + " ev/s";
  }

  function updateCamera(key, camera) {
    const {image, fields, fallbackModel} = cards.get(key);
    const online = Boolean(camera.connected);
    const eventSensor = key === "evk4";
    const missingSDK = eventSensor && camera.sdk_available === false;
    const visible = updatePreview(image, key, online && !page.hidden);
    fields.state.textContent = visible ? "在线" : online ? "接收画面中" : missingSDK ? "SDK 未就绪" : "未连接";
    fields.state.className = "state-chip " + (visible ? "online" : "offline");
    fields.placeholder.textContent = online ? "等待预览画面" :
      missingSDK ? "等待事件相机 SDK" : eventSensor ? "等待 EVK4 事件流" : "等待 RGB 视频流";
    fields.model.textContent = camera.model || fallbackModel;
    fields.device.textContent = camera.camera_serial ? "SN " + camera.camera_serial :
      eventSensor && camera.usb_speed_mbps ? "USB " + camera.usb_speed_mbps + " Mbps · " + camera.encoding : camera.device || "";
    fields.device.title = camera.device || "";
    fields.size.textContent = online && camera.width && camera.height ? camera.width + " × " + camera.height : "—";
    fields.rate.textContent = online ? (eventSensor ? eventRate(camera.event_rate_eps) :
      Number.isFinite(camera.fps) && camera.fps > 0 ? camera.fps.toFixed(1) + " FPS" : "—") : "—";
    fields.aux.textContent = eventSensor ? (camera.event_window_us ? (camera.event_window_us / 1000) + " ms" : "—") :
      camera.usb_speed_mbps ? camera.usb_speed_mbps + " Mbps" : "—";
    if (fields.details.parentElement.open) {
      const received = Number.isFinite(camera.last_frame_ms) ? new Date(camera.last_frame_ms).toLocaleTimeString("zh-CN", {hour12:false, fractionalSecondDigits:3, hour:"2-digit", minute:"2-digit", second:"2-digit"}) : "—";
      const metrics = [
        ["设备节点", camera.device || "—"],
        ["本机接收时间", received],
        [eventSensor ? "累计预览帧" : "累计采集帧", camera.frames ?? "—"]
      ];
      if (eventSensor) metrics.push(["事件设备时间", Number.isFinite(camera.sensor_time_us) ? camera.sensor_time_us + " µs" : "—"]);
      if (eventSensor) metrics.push(["事件时钟", camera.clock_sync || "—"]);
      if (eventSensor && Number.isFinite(camera.event_clock_offset_ns)) metrics.push(["主机时钟偏移", (camera.event_clock_offset_ns / 1e6).toFixed(3) + " ms"]);
      if (eventSensor && Number.isFinite(camera.event_clock_jitter_ns)) metrics.push(["对时抖动", (camera.event_clock_jitter_ns / 1e6).toFixed(3) + " ms"]);
      else if (camera.transport === "SSH") metrics.push(["工控机帧号", camera.sequence]);
      else metrics.push(["读取或预览失败", camera.dropped ?? "—"]);
      if (camera.exposure_us) metrics.push(["快门 / 增益", camera.exposure_us / 1000 + " ms / " + camera.gain]);
      if (camera.connected && camera.preview_ball_px) metrics.push(["橙球候选 · px", camera.preview_ball_px.map(x=>x.toFixed(1)).join(", ")]);
      if (camera.error) metrics.push(["设备信息", camera.error]);
      fillMetrics(fields.details, metrics);
    }
  }

  let latestCameras = {};
  let telemetryAvailable = false;
  function update(cameras, available) {
    latestCameras = cameras;
    telemetryAvailable = available;
    if (page.hidden) return;
    let onlineCount = 0;
    for (const key of cards.keys()) {
      const camera = cameras[key] || {};
      updateCamera(key, camera);
      if (camera.connected) onlineCount++;
    }
    const badge = document.getElementById("experiment-connections");
    badge.textContent = available ? onlineCount + " / 4 在线" : "监测服务未连接";
    badge.className = "state-chip " + (onlineCount === 4 ? "online" : "offline");
    const fixedCount = Number(Boolean(cameras.fixed1?.connected)) + Number(Boolean(cameras.fixed2?.connected));
    document.getElementById("fixed-pair-count").textContent = available ? fixedCount + " / 2 在线" : "— / 2";
  }

  const replay = document.getElementById("base-replay");
  const status = document.getElementById("base-status");
  const summary = document.getElementById("base-summary");
  const result = document.getElementById("base-result");
  const source = document.getElementById("base-source");
  function describeSource() {
    document.getElementById("base-source-note").textContent = source.value
      ? "用实拍帧对估计来球并计算候选轨迹。所有时刻沿用采集数据的时间轴。"
      : "使用合成观测验证右臂拦截与闭爪时序。";
  }
  source.addEventListener("change", describeSource);
  function updateSources(sessions) {
    if (!Array.isArray(sessions)) return;
    const existing = Array.from(source.options).slice(1);
    if (sessions.length === existing.length && sessions.every((name, i) => existing[i].value === name)) return;
    const selected = source.value;
    source.replaceChildren(new Option("合成单发", ""), ...sessions.map(name => new Option(name, name)));
    source.value = sessions.includes(selected) ? selected : "";
    document.getElementById("base-source-label").hidden = !sessions.length;
    describeSource();
  }
  let baseTimer = 0;
  let baseRequest = 0;
  let submitting = false;

  function showBase(data) {
    updateSources(data.sessions);
    const labels = {idle:"待运行", running:"回放中", complete:"回放完成", error:"运行异常"};
    status.textContent = labels[data.status] || "服务未连接";
    const sample = data.result;
    const shadow = data.status === "complete" && sample?.mode === "shadow_replay";
    const evaluated = !shadow && data.status === "complete" && typeof sample?.caught === "boolean";
    status.className = "state-chip " + (shadow ? (sample.first_candidate_plan ? "online" : "warning") : evaluated ? (sample.caught ? "online" : "warning") :
      data.status === "error" ? "bad" : "offline");
    summary.textContent = data.summary || "等待离线回放服务";
    replay.disabled = submitting || data.status === "running" || !(data.status in labels);
    source.disabled = replay.disabled;
    result.hidden = !evaluated && !shadow;
    if (shadow) {
      const plan = sample.first_candidate_plan;
      const metrics = [
        ["双目对（有效 / 总数）", (sample.accepted_pairs ?? "—") + " / " + (sample.stereo_pairs ?? "—")],
        ["拟合状态数", sample.fitted_states ?? "—"],
        ["候选轨迹", plan ? "已生成" : sample.planning_configured ? "无可行轨迹" : "未配置运控参数"]
      ];
      if (plan) metrics.push(
        ["轨迹路点", plan.joint_trajectory?.length ?? "—"],
        ["计划闭爪时刻", fmtSeconds(plan.close_command_s)],
        ["预计拦截时刻", fmtSeconds(plan.intercept_s)]
      );
      fillMetrics(result, metrics);
    }
    if (evaluated) {
      fillMetrics(result, [
        ["仿真留球", sample.caught ? "接住" : "未接住"],
        ["末段双指接触", fmtSeconds(sample.final_two_finger_contact_s)],
        ["双目对（有效 / 总数）", (sample.accepted_pairs ?? "—") + " / " + (sample.stereo_pairs ?? "—")]
      ]);
    }
  }
  function fmtSeconds(t) { return Number.isFinite(t) ? t.toFixed(3) + " s" : "—"; }

  async function requestBase(start = false) {
    const request = ++baseRequest;
    clearTimeout(baseTimer);
    try {
      const response = await fetch(start ? "/api/experiment/base/replay" : "/api/experiment/base", {
        method:start ? "POST" : "GET", cache:"no-store", signal:AbortSignal.timeout(4000),
        ...(start ? {headers:{"Content-Type":"application/json"}, body:JSON.stringify(source.value ? {session:source.value} : {})} : {})
      });
      if (!response.ok) throw new Error("HTTP " + response.status);
      const data = await response.json();
      if (request === baseRequest) showBase(data);
    } catch (error) {
      if (request === baseRequest) showBase({summary:"暂时无法读取离线回放状态（" + error.message + "）"});
    } finally {
      if (request === baseRequest && !page.hidden) baseTimer = setTimeout(requestBase, 1600);
    }
  }

  replay.addEventListener("click", async () => {
    if (submitting || replay.disabled) return;
    submitting = true;
    source.disabled = true;
    replay.disabled = true;
    await requestBase(true);
    submitting = false;
    if (!page.hidden) requestBase();
  });

  function selectView() {
    page.hidden = location.hash !== "#experiment";
    for (const id of ["overview", "control", "telemetry"]) document.getElementById(id).hidden = !page.hidden;
    if (!page.hidden) {
      for (const side of ["left","right"]) updatePreview(document.getElementById("cam-" + side + "-image"), side, false);
      update(latestCameras, telemetryAvailable);
      requestBase();
      window.scrollTo(0,0);
    } else {
      clearTimeout(baseTimer);
      ++baseRequest;
      for (const [key, {image}] of cards) updatePreview(image, key, false);
      // The destination can be hidden when the browser first processes the hash.
      const target = ["#overview","#control","#telemetry"].includes(location.hash) && document.querySelector(location.hash);
      if (target) target.scrollIntoView({block:"start"});
    }
  }
  selectView();
  window.addEventListener("hashchange", selectView);
  return {update, isActive:() => !page.hidden};
})();
