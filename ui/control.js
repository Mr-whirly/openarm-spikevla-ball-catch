(() => {
  const token = crypto.randomUUID();
  const rows = [];
  const grips = {};
  let state = {}, owner = false, pending = false, revision = 0, error = "";
  const phases = {idle:"监测中", starting:"启动中", active:"已接管", paused:"已暂停",
    returning:"回位中", parked:"下垂位保持", fault:"控制异常", ending:"结束中"};
  const number = q => Number.isFinite(q) ? q.toFixed(3) : "—";
  for (const [s, side] of ["左臂", "右臂"].entries()) {
    const block = document.createElement("div");
    block.innerHTML = `<div class="slider-head"><b>${side}</b><span id="slider-bus-${s}">—</span><span>反馈</span><span>目标 rad</span></div>`;
    $("sliders").append(block);
    for (let j=0; j<7; j++) {
      const i=s*7+j, row=document.createElement("div");
      row.className="slider-line";
      row.innerHTML=`<label for="joint-${i}">J${j+1}</label>
        <div class="joint-travel"><input id="joint-${i}" type="range" aria-label="${side} J${j+1} 目标滑条" step="any" disabled><small></small></div>
        <span class="measured"></span><form class="rad-entry"><input id="rad-${i}" type="number" step="any" required aria-label="${side} J${j+1} 目标弧度" disabled><button aria-label="发送${side} J${j+1}目标" disabled>发送</button></form>`;
      block.append(row);
      const input=row.querySelector("[type=range]"), field=row.querySelector("[type=number]");
      const r={input,field,actual:row.querySelector(".measured"),bounds:row.querySelector("small"),
        send:row.querySelector("button"),editing:false,dirty:false};
      rows.push(r);
      async function submit(rad) {
        const ok=await command("joint",{index:i,rad,revision:++revision});
        if(ok) r.dirty=false;
        r.editing=false;
      }
      input.oninput=()=>{r.editing=true;field.value=String(+Number(input.value).toFixed(7));};
      input.onchange=()=>submit(Number(input.value));
      input.onpointercancel=()=>{r.editing=false;};
      input.onblur=()=>{r.editing=false;};
      field.oninput=()=>{r.dirty=true;};
      row.querySelector("form").onsubmit=(ev)=>{
        ev.preventDefault();
        if(!field.disabled && field.reportValidity()) submit(field.valueAsNumber);
      };
    }
    const capture=document.createElement("details");
    capture.className="joint-calibration";
    capture.innerHTML=`<summary>记录本机工作限位</summary><p>支撑手臂，在未使能时将关节摆到已确认的工作端点，再读取当前位置。本次服务重启后需重录。</p>
      <select aria-label="${side}待记录关节">${Array.from({length:7},(_,j)=>`<option value="${s*7+j}">J${j+1}</option>`).join("")}</select>
      <button data-limit="min">记录最小值</button> <button data-limit="max">记录最大值</button>`;
    block.append(capture);
    for(const b of capture.querySelectorAll("button")){
      b.onclick=()=>action("capture_joint_limit",{index:+capture.querySelector("select").value,endpoint:b.dataset.limit});
    }
    const key=s===0?"left":"right";
    const panel=document.createElement("div");
    panel.className="grip";
    panel.innerHTML=`<div class="grip-head"><b>${side}夹爪 <small>ID 8</small></b><output></output></div>
      <div class="control-actions"><button data-action="open">张开</button><button data-action="close">闭合</button><button data-action="stop" hidden>停止</button></div>
      <label class="grip-travel">目标开度 <input type="range" aria-label="${side}夹爪目标开度" min="0" max="100" step="1" disabled><b>—</b></label>
      <small class="grip-state" role="status"></small>
      <details><summary>记录工作位</summary><p>固定手臂，确认夹爪未使能、连杆活动顺畅。分别摆到两处工作位置，避开机械硬限位，再读取当前位置。</p>
      <button data-capture="open">记录张开位</button> <button data-capture="close">记录闭合位</button></details>`;
    block.append(panel);
    grips[key]=panel;
    const opening=panel.querySelector(".grip-travel input");
    opening.oninput=()=>{opening.dataset.editing="1";panel.querySelector(".grip-travel b").textContent=opening.value+"%";};
    opening.onchange=async()=>{
      try {await command("grip",{side:key,action:"position",percent:opening.valueAsNumber});}
      finally {delete opening.dataset.editing;}
    };
    opening.onpointercancel=opening.onblur=()=>{delete opening.dataset.editing;};
    for(const button of panel.querySelectorAll("[data-action]")){
      button.onclick=()=>action("grip",{side:key,action:button.dataset.action});
    }
    for(const button of panel.querySelectorAll("[data-capture]")){
      button.onclick=()=>action("capture_gripper",{side:key,action:button.dataset.capture});
    }
  }
  function render(c) {
    state=c;
    const p=c.phase, idle=p==="idle", active=p==="active";
    if (idle) owner=false;
    $("phase").textContent=(idle ? "" : "真机 · ")+(phases[p]||"离线");
    const base=window.liveBaseStatus;
    $("control-badge").textContent=base?.hardware ? "真机 Base 接管" : base?.cleanup_unverified ? "驱动待核对" : p==="fault"?"控制异常":idle?"实机监测":"真机会话";
    $("control-badge").parentElement.dataset.phase=base?.hardware ? "active" : base?.cleanup_unverified ? "fault" : p;
    $("phase").dataset.phase=p;
    $("control-note").textContent=c.note||"等待控制服务";
    $("control-error").textContent=error;
    $("hardware").hidden=!idle;
    $("cancel").hidden=c.mode==="grippers" || !(owner && ["active","paused"].includes(p));
    $("pause").hidden=!["active","returning"].includes(p);
    $("end").hidden=idle || p==="ending";
    $("resume").hidden=!["paused","parked"].includes(p);
    for(const id of ["hardware","resume","cancel","pause","end"]) $(id).disabled=pending;
    if(!c.live_can && !c.remote_manual) $("hardware").disabled=true;
    if(base?.active) $("hardware").disabled=true;
    $("goto-preparation").hidden=!(active && c.remote_manual);
    $("goto-preparation").disabled=pending;
    $("record-preparation").hidden=!(active && c.remote_manual);
    $("record-preparation").disabled=pending;
    for(const [side,panel] of Object.entries(grips)){
      const channel=c.grippers?.[side], points=c.gripper_points?.[side] || {};
      const ready=Number.isFinite(points.open) && Number.isFinite(points.close);
      const simulated=false;
      const movingFeedback=channel?.busy && c.fresh && Number.isFinite(channel.actual);
      const q=simulated || movingFeedback ? channel?.actual : window.gripTelemetry?.[side];
      const endpoints=simulated ? channel?.points : points;
      const span=endpoints?.open-endpoints?.close;
      const measuredPct=Number.isFinite(q) && Number.isFinite(span) && span!==0 ? 100*(q-endpoints.close)/span : null;
      panel.querySelector("output").textContent=number(q)+" rad"+(measuredPct===null?"":" · 实测 "+Math.round(measuredPct)+"%");
      const opening=panel.querySelector(".grip-travel input");
      const remoteGripReady=c.remote_manual && side==="right" && ready;
      opening.disabled=!(owner && active && c.fresh && (channel?.available || remoteGripReady) && !channel?.busy);
      if(!opening.dataset.editing || opening.disabled){
        const pct=channel?.target_percent ?? measuredPct;
        opening.value=String(pct??0);
        panel.querySelector(".grip-travel b").textContent=Number.isFinite(pct)?Math.round(pct)+"%":"—";
      }
      panel.querySelector(".grip-state").textContent=channel?.busy ? channel.note :
        simulated || ready ? (channel?.note || "工作位已记录") : "待记录张开位和闭合位";
      const details=panel.querySelector("details");
      details.hidden=!idle || Boolean(base?.active) || !c.live_can;
      for(const b of panel.querySelectorAll("[data-capture]")){
        const k=b.dataset.capture;
        b.disabled=pending || !Number.isFinite(q);
        b.textContent=(k==="open"?"记录张开位":"记录闭合位")+(points[k]!=null?" · "+number(points[k])+" rad":"");
      }
      for(const b of panel.querySelectorAll("[data-action]")){
        const stop=b.dataset.action==="stop";
        b.hidden=stop && !channel?.busy;
        b.disabled=!(owner && active && (stop ? channel?.busy : c.fresh && (channel?.available || remoteGripReady) && !channel?.busy));
      }
    }
    for(const cal of document.querySelectorAll(".joint-calibration")){
      cal.hidden=!idle || Boolean(base?.active) || !c.live_can;
      for(const b of cal.querySelectorAll("button")) b.disabled=pending;
    }
    rows.forEach((r,i)=>{
      const q=idle || c.mode==="grippers" ? window.armTelemetry?.[i] : c.fresh ? c.actual?.[i] : null;
      const g=idle ? null : c.target?.[i];
      r.actual.textContent=number(q);
      r.input.disabled=c.mode==="grippers" || !(owner && active && c.fresh) || (Array.isArray(c.allowed_indices) && !c.allowed_indices.includes(i));
      const bounds=c.limits?.[i];
      r.field.disabled=r.send.disabled=r.input.disabled;
      if(bounds){
        r.input.min=r.field.min=String(bounds[0]);
        r.input.max=r.field.max=String(bounds[1]);
        const sources=c.recorded_limits?.[i]||[];
        const label=c.remote_manual && i>=7 ? "CAN2可控" : (sources.length ? "实测" : "模型");
        r.bounds.textContent=bounds.map((v,k)=>String(v)+" "+(sources[k]||label!=="模型" ? label : "模型")).join(" ～ ");
      }
      if(r.input.disabled) r.dirty=false;
      if(!r.editing || r.input.disabled){
        r.input.value=String(g??q??0);
        if(!r.dirty && (r.field.disabled || document.activeElement!==r.field)) {
          r.field.value=Number.isFinite(g??q)?String(+(g??q).toFixed(7)):"";
        }
      }
    });
  }
  async function command(op, fields={}) {
    try {
      const res=await fetch("/api/control",{method:"POST",headers:{"Content-Type":"application/json","X-Control-Session":token},
        body:JSON.stringify({op,...fields}), signal:AbortSignal.timeout(3500)});
      const c=await res.json();
      if(!res.ok) throw Error(c.error||"控制请求失败");
      if(op==="start"||op==="resume") owner=true;
      if(op!=="beat") error="";
      render(c);
      return true;
    } catch(e) {
      if(op!=="beat") {error=e.message; $("control-error").textContent=error;}
      return false;
    }
  }
  async function action(op, fields) {
    if(pending) return;
    pending=true; render(state);
    try{await command(op,fields);}finally{pending=false;render(state);}
  }
  $("hardware").onclick=()=>$("takeover").showModal();
  $("takeover").onclose=()=>{if($("takeover").returnValue==="start")action("start",{mode:"hardware",confirmed:true});$("takeover").returnValue="";};
  $("cancel").onclick=()=>action("return");
  $("pause").onclick=()=>action("pause",{confirmed:true});
  $("resume").onclick=()=>action("resume");
  $("goto-preparation").onclick=()=>{
    if(confirm("将右臂移动到已保存的预备接球姿态。请确认右臂周围无障碍、前臂和腕部有支撑、夹口无人、急停可及。"))
      action("goto_prepare",{confirmed:true});
  };
  $("record-preparation").onclick=()=>action("record_prepare",{confirmed:true});
  $("end").onclick=()=>{if(state.mode!=="hardware"||confirm("请先支撑右臂。结束后驱动将下使能，确定结束？"))action("end",{confirmed:true});};
  async function poll(){
    try{
      if(owner && !["ending","idle"].includes(state.phase)) await command("beat");
      const res=await fetch("/api/control",{cache:"no-store",signal:AbortSignal.timeout(1800)});
      if(!res.ok)throw Error();
      render(await res.json());
    }catch{render({...state, fresh:false,note:"工作台连接中断，等待反馈"});}
    setTimeout(poll,300);
  }
  poll();
})();
