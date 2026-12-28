// Operator-selected preparation pose. The server snapshots disabled feedback
// at start and refreshes that pose until this session is explicitly stopped.
const prepareHold = (() => {
  const el = id => document.getElementById(id);
  const token = crypto.randomUUID();
  let active = false;
  let pending = false;
  const labels = {idle:"待开始", starting:"正在接管", preparing:"保持中", ready:"保持中", succeeded:"保持中", stopping:"正在停止", fault:"异常", offline:"服务离线"};

  function render(state = {}, remote = false) {
    const phase = state.phase || "offline";
    active = Boolean(state.active);
    const chip = el("prepare-hold-phase");
    chip.textContent = labels[phase] || phase;
    chip.className = "state-chip " + (phase === "fault" ? "bad" : active ? "warning" : phase === "idle" ? "offline" : "warning");
    el("prepare-hold-note").textContent = state.note || "等待手动摆好双臂后开始保持";
    const target = state.target;
    el("prepare-hold-target").textContent = target ?
      `已锁定 · 左 ${target.left_q_rad.map(v => Number(v).toFixed(3)).join(" / ")} · 右 ${target.right_q_rad.map(v => Number(v).toFixed(3)).join(" / ")} rad` : "";
    el("prepare-hold-start").disabled = pending || active || !remote;
    el("prepare-hold-stop").hidden = !active;
    el("prepare-hold-stop").disabled = pending;
    if (phase !== "fault") el("prepare-hold-error").textContent = "";
    if (state.fault) el("prepare-hold-error").textContent = state.fault;
  }

  async function post(op, confirmed = false) {
    const response = await fetch("/api/prepare-hold", {
      method:"POST", cache:"no-store",
      headers:{"Content-Type":"application/json", "X-Control-Session":token},
      body:JSON.stringify({op, confirmed}), signal:AbortSignal.timeout(3500)
    });
    const data = await response.json();
    if (!response.ok) throw Error(data.error || "保持请求失败");
    return data;
  }

  async function act(op) {
    if (pending) return;
    if (op === "start" && !confirm("确认现场安全、双臂处于失能状态且已手动摆好准备姿态？点击确定后，系统只保持当前反馈角度，不执行旧的固定准备目标。")) return;
    if (op === "stop" && !confirm("停止保持并请求双臂下使能？")) return;
    pending = true;
    try {
      render(await post(op, op === "start"), true);
    } catch (error) {
      el("prepare-hold-error").textContent = error.message;
    } finally {
      pending = false;
    }
  }

  el("prepare-hold-start").addEventListener("click", () => act("start"));
  el("prepare-hold-stop").addEventListener("click", () => act("stop"));
  setInterval(async () => {
    if (!active || pending) return;
    try { render(await post("beat"), true); } catch (error) { el("prepare-hold-error").textContent = error.message; }
  }, 500);
  return {render};
})();
