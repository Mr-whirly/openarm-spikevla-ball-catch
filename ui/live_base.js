// Session heartbeat belongs only to the browser that started the live observer.
const liveBase = (() => {
  const el = id => document.getElementById(id);
  const token = crypto.randomUUID();
  const names = {offline:"未连接", idle:"待接管", observing:"双目试算", arming:"双臂抬臂准备", preparing:"双臂抬臂准备", waiting:"等待发球",
    intercepting:"拦截中", holding:"夹持候选", releasing:"放球中", released:"已放球", stopped:"已停止", fault:"异常"};
  let owned = false, sending = false, heartbeatPending = false;

  let relative = null;
  async function readTiming() {
    try {
      const r = await fetch("/rgb_time.json", {cache:"no-store", signal:AbortSignal.timeout(1800)});
      relative = r.ok ? await r.json() : null;
    } catch {relative = null;}
  }
  readTiming();
  setInterval(readTiming, 15000);
  function timing(cameras, session) {
    const roles = ["fixed1","fixed2"];
    const both = roles.every(k=>cameras?.[k]?.connected && Number.isFinite(cameras[k].driver_timestamp_s));
    const verified = session?.active && session.pair_ready;
    const keys = ["boot_id","stream_id","camera_serial","device","width","height","gain","exposure_us"];
    const matched = both && relative?.source === "relative_optical" && Number.isFinite(relative.correction_s)
      && roles.every(k=>keys.every(field => cameras[k][field] != null &&
        cameras[k][field] === relative.streams?.[k]?.[field]));
    const chip = el("sync-label");
    chip.className = "state-chip " + (verified ? "online" : "warning");
    el("relative-correction").textContent = "—";
    el("relative-phase").textContent = "—";
    if (!matched) {
      el("relative-note").textContent = !both ? "等待两路固定 RGB 的时间戳。" :
        "当前采集会话缺少有效的相对标定，需复测。";
      return;
    }
    if (!verified) {
      chip.textContent = "相对对时";
      el("live-clock").textContent = "以 RGB 1 为参考";
      el("live-optical").textContent = "离线初值";
    }
    const correction = 1000 * relative.correction_s;
    el("relative-correction").textContent = correction.toFixed(3)+" ms";
    const gap = 1000 * (cameras.fixed2.driver_timestamp_s - cameras.fixed1.driver_timestamp_s) + correction;
    // Latest samples may come from adjacent cycles. Estimate phase only, never claim an actual pair.
    const period = 11.1276; // measured D405 848 x 480 / 90 fps period, ms
    const phase = Math.abs(gap - period*Math.round(gap/period));
    const fresh = Math.abs(gap)<2*period && roles.every(k=>Math.abs(cameras[k].fps-90)<8);
    el("relative-phase").textContent = fresh ? phase.toFixed(2)+" ms" : "样本不足";
    el("relative-note").textContent = verified ? "真机按实测曝光时间配对。EVK4 单独对时。" :
      (fresh && phase>3 ? "估计已超 3 ms 配对门槛。" : "") + "仅供观测，未校准主机曝光时刻。";
  }

  function render(s) {
    if (!s) return;
    if (s.active === false) owned = false;
    if (s.phase !== "offline") window.liveBaseStatus = s;
    el("live-base-phase").textContent = names[s.phase] || s.phase;
    el("live-base-phase").className = "state-chip " + (s.phase === "fault" ? "bad" : s.hardware ? "warning" : "offline");
    el("live-base-note").textContent = s.note;
    const prep = s.preparation || {};
    el("live-preparation-note").textContent = prep.configured
      ? "预备姿态 · 已载入手动控制台保存配置"
      : "预备姿态 · 尚未保存";
    const missing = s.missing || [];
    const labels = {"base_live_vision.json":"双目、TCP 与时序", "base_execution.json":"接球区域与跟踪误差", "base_gripper.json":"40 mm 球的夹持参数"};
    const list = missing.map(item => {
      const name = item.replace(/base_(live_vision|execution|gripper)\.json/, key => labels[key]); const li = document.createElement("li"); li.textContent = name; return li; });
    el("live-base-missing").replaceChildren(...list);
    el("live-observe").disabled = sending || s.phase === "offline" || s.active || missing.some(v => v.startsWith("固定") || v.startsWith("base_live_vision"));
    el("live-arm").disabled = sending || !owned || s.phase !== "observing" || !s.pair_ready || missing.length !== 0;
    el("live-release").hidden = !owned || s.phase !== "holding";
    el("live-stop").hidden = !s.active;
    const box = el("live-base-feedback");
    const values = [];
    if (Array.isArray(s.target_m)) values.push(["拦截点 · m", s.target_m.map(v=>v.toFixed(3)).join(" / ")]);
    if (Array.isArray(s.arm?.q_rad) && s.arm.q_rad.length) values.push(["右臂实测 · rad", s.arm.q_rad.map(v=>v.toFixed(2)).join(" / ")]);
    if (s.gripper?.phase) {
      const gripLabels = {ready:"张开待命", scheduled:"等待闭合时刻", closing:"闭合中", contact_candidate:"持续接触", releasing:"张开中", released:"已张开"};
      values.push(["右爪反馈", s.gripper.note || gripLabels[s.gripper.phase] || s.gripper.phase]);
    }
    const event = s.vision?.event_fusion;
    if (event) {
      const eventLabels = {fused:"已融合", rgb_only:"RGB主导", waiting:"等待事件帧", unavailable:"不可用", disabled:"未启用"};
      const count = Number.isFinite(event.event_count) ? ` · ${event.event_count} events` : "";
      values.push(["EVK4 融合", (eventLabels[event.mode] || event.mode || "待测") + count]);
    }
    const rows = values.map(([k,v])=>{const row=document.createElement("div"), dt=document.createElement("dt"), dd=document.createElement("dd");dt.textContent=k;dd.textContent=v;row.append(dt,dd);return row;});
    box.replaceChildren(...rows);
    box.hidden = !rows.length;
    const verified = s.active && s.pair_ready;
    el("sync-label").textContent = verified ? "双目已配对" : "待核验";
    el("live-optical").textContent = verified ? "已载入现场标定" : "等待实测配置";
    el("live-clock").textContent = verified ? "双目时间映射有效" : "现场待验证";
  }

  async function post(op, confirmed=false) {
    const r = await fetch("/api/experiment/live", {method:"POST",cache:"no-store",
      headers:{"Content-Type":"application/json","X-Control-Session":token},
      body:JSON.stringify({op,confirmed}),signal:AbortSignal.timeout(2000)});
    const data = await r.json();
    if (!r.ok) throw Error(data.error || "请求失败");
    return data;
  }
  async function act(op, question) {
    if(sending || (question && !confirm(question))) return;
    sending = true;
    try {
      const data = await post(op, Boolean(question));
      if(op === "observe") owned = true;
      el("live-base-error").textContent = "";
      render(data);
    } catch(e) {el("live-base-error").textContent = e.message;}
    finally {sending=false;}
  }
  el("live-observe").onclick=()=>act("observe");
  el("live-arm").onclick=()=>act("arm","本次将执行已保存的真机接管预备姿态，再使能右臂和夹爪接受一颗来球。请核对 can2、预张开的空爪、底盘与升降固定、球路无人、断电支撑与急停就绪。系统进入“等待发球”后再启动发球机。");
  el("live-release").onclick=()=>act("release","确认球下方已清空并已支撑机械臂？放球后结束接管、请求下使能。");
  el("live-stop").onclick=()=>act("stop");
  setInterval(async()=>{
    if (!owned || heartbeatPending) return;
    heartbeatPending=true;
    try {render(await post("beat"));} catch(e) {el("live-base-error").textContent=e.message;}
    finally {heartbeatPending=false;}
  },500);
  const captureButton = el("record-stereo");
  let captureActive = false, capturePending = false, captureError = "";
  function renderCapture(status, bothOnline, eventOnline) {
    captureButton.dataset.events = eventOnline ? "1" : "0";
    captureActive = Boolean(status?.active);
    captureButton.disabled = capturePending || !status || (!captureActive && !bothOnline);
    captureButton.textContent = captureActive ? "结束标定采集" : eventOnline ? "采集双目原图与 EVK4 RAW · 3 秒" : "采集双目标定原图 · 3 秒";
    const phases = {recording:"采集中", complete:"已保存", stopped:"已停止", failed:"采集失败", partial:"已保存部分帧", limited:"已达到容量上限"};
    const counts = status?.frames;
    const gaps = status?.driver_gap_count;
    const gapLabel = gaps && (gaps.fixed1 || gaps.fixed2) ?
      "长帧间隔 " + gaps.fixed1 + " / " + gaps.fixed2 + " 次" : "";
    el("record-status").textContent = captureError || (status?.directory ?
      [phases[status.phase] || status.phase, counts ? counts.fixed1 + " / " + counts.fixed2 + " 帧" : "",
       status.evk4?.bytes ? "EVK4 RAW " + (status.evk4.bytes/1048576).toFixed(1) + " MiB" : "", gapLabel, status.message, status.directory].filter(Boolean).join(" · ") : "");
  }
  captureButton.onclick = async () => {
    if (capturePending) return;
    capturePending=true; captureButton.disabled=true; captureError="";
    try {
      const response=await fetch("/api/experiment/calibration-capture", {method:"POST",
        headers:{"Content-Type":"application/json"}, body:JSON.stringify({op:captureActive?"stop":"start",duration_s:3,include_events:captureButton.dataset.events==="1"}),
        signal:AbortSignal.timeout(2500)});
      const reply=await response.json();
      if(!response.ok) throw Error(reply.error || "采集请求失败");
      renderCapture(reply,true,captureButton.dataset.events==="1");
    } catch(e) {captureError=e.message; el("record-status").textContent=captureError;}
    finally {capturePending=false;}
  };

  return {render,renderCapture,timing};
})();
