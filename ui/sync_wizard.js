(() => {
  const $ = id => document.getElementById(id);
  const start = $("start"), fit = $("fit"), stage = $("stage"), result = $("result"), bar = $("bar"), chip = $("round-chip");
  const dirs = [];
  let busy = false;
  function setRound() { chip.textContent = dirs.length < 4 ? `第 ${dirs.length + 1} / 4 段` : "4 段已完成"; bar.style.width = `${dirs.length * 25}%`; }
  function setActive(step) { [1,2,3].forEach(i => $("step-"+i).classList.toggle("active", i === step)); }
  async function state() { return (await fetch("/api/state", {cache:"no-store"})).json(); }
  async function waitCapture() {
    for (let i=0;i<60;i++) { const s=await state(), c=s.calibration_capture||{}; if(!c.active&&["complete","limited","failed","stopped"].includes(c.phase)) return c; await new Promise(r=>setTimeout(r,250)); }
    throw Error("采集状态超时");
  }
  async function runRound() {
    if (busy || dirs.length >= 4) return; busy=true; start.disabled=true; fit.disabled=true; const n=dirs.length+1;
    try {
      setActive(1); for(let i=3;i>0;i--){stage.textContent=`第 ${n} 段将在 ${i} 秒后开始，请准备左→右→左往返`;await new Promise(r=>setTimeout(r,1000));}
      setActive(2); stage.textContent="采集中，请快速完成左→右→左往返";
      const r=await fetch("/api/experiment/calibration-capture",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({op:"start",duration_s:3,include_events:false})});
      if(!r.ok) throw Error((await r.json()).error||"无法开始采集");
      const c=await waitCapture(); if(c.phase!=="complete") throw Error(c.message||"采集不完整");
      stage.textContent="正在检查两路亮斑覆盖率和往返轨迹";
      const checkReply=await fetch("/api/experiment/time-sync/check",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({op:"check",directory:c.directory,roi:{fixed1:[0,0,848,480],fixed2:[0,0,848,480]}}));
      const check=await checkReply.json();
      if(!checkReply.ok) throw Error(check.error||"单段检查失败");
      if(!check.ok) throw Error((check.errors||["单段检查未通过"]).join("；"));
      dirs.push(c.directory); setRound(); result.textContent=`第 ${n} 段通过 · ${c.frames.fixed1} / ${c.frames.fixed2} 帧 · ${c.directory}`;
      if(dirs.length<4){stage.textContent=`第 ${n} 段完成，准备下一段`;start.textContent=`开始第 ${dirs.length+1} 段 · 3 秒`;setActive(1);}else{stage.textContent="4 段采集完成，可运行独立对时拟合";start.textContent="采集已完成";fit.disabled=false;setActive(3);}
    }catch(e){stage.textContent=e.message||"采集失败";result.textContent="请从当前段重试";start.textContent=`重试第 ${n} 段 · 3 秒`;}
    finally{busy=false;if(dirs.length<4)start.disabled=false;}
  }
  async function runFit(){if(busy||dirs.length!==4)return;busy=true;fit.disabled=true;stage.textContent="正在执行 2 段拟合 + 2 段独立检查";try{const r=await fetch("/api/experiment/time-sync",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({op:"fit",directories:dirs,roi:{fixed1:[0,0,848,480],fixed2:[0,0,848,480]}})});const x=await r.json();if(!r.ok)throw Error(x.error||"对时拟合失败");stage.textContent="对时拟合通过，结果已发布到工作台";result.textContent=x.session+" · "+(x.output||"");}catch(e){dirs.length=0;setRound();start.disabled=false;start.textContent="开始第 1 段 · 3 秒";stage.textContent=e.message||"对时拟合失败";result.textContent="本轮数据未记录为有效对时，请重新采集";}finally{busy=false;}}
  start.onclick=runRound;fit.onclick=runFit;setRound();
  async function poll(){try{const s=await state();for(const k of ["fixed1","fixed2"]){const c=s.cameras?.[k]||{};$(k+"-state").textContent=c.connected?"在线":"离线";$(k+"-state").style.color=c.connected?"#16835a":"#c44b4b";$(k+"-meta").textContent=c.connected?`${c.width}×${c.height} · ${Number(c.fps||0).toFixed(1)} FPS · USB ${c.usb_speed_mbps||"—"} Mbps`:c.error||"等待设备";}}catch(e){}setTimeout(poll,1000)}poll();
})();
