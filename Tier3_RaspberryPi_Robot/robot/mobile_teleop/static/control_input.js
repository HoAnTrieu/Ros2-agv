/* Pure input conversion. No network, storage or robot side effects. */
(function (root) {
  'use strict';
  const finite = (v, low, high) => typeof v === 'number' && Number.isFinite(v) && v >= low && v <= high;
  function validateSettings(raw) {
    if (!raw || !finite(raw.vx, 0, .30) || !finite(raw.vy, 0, .30) || !finite(raw.wz, 0, .45)) return null;
    return {vx:raw.vx, vy:raw.vy, wz:raw.wz};
  }
  function scaleIntent(intent, limits) {
    if (!validateSettings(limits) || !intent || !['vx','vy','wz'].every(k => finite(intent[k], -1, 1))) return {vx:0,vy:0,wz:0};
    let vx = intent.vx * limits.vx, vy = intent.vy * limits.vy;
    const norm = Math.hypot(vx, vy);
    if (norm > .30) {vx *= .30 / norm; vy *= .30 / norm;}
    return {vx:vx || 0, vy:vy || 0, wz:intent.wz * limits.wz || 0};
  }
  function deviceKey(pad) { return JSON.stringify([pad.id, pad.mapping, pad.axes.length, pad.buttons.length]); }
  function validateMapping(pad, m) {
    const index = (v,n) => Number.isInteger(v) && v >= 0 && v < n;
    if (!pad || !m || m.device !== deviceKey(pad) ||
        ![m.x,m.y,m.yaw].every(v=>index(v,pad.axes.length)) || new Set([m.x,m.y,m.yaw]).size!==3 ||
        ![m.xSign,m.ySign,m.yawSign].every(v=>v===1 || v===-1) || !index(m.stop,pad.buttons.length) || !m.rt) return false;
    const r=m.rt;
    return ['button','axis'].includes(r.kind) && index(r.index,r.kind==='button'?pad.buttons.length:pad.axes.length) &&
      finite(r.rest,r.kind==='button'?0:-1,1) && finite(r.full,r.kind==='button'?0:-1,1) && Math.abs(r.full-r.rest)>=.5 &&
      (r.kind==='button' ? r.index!==m.stop : ![m.x,m.y,m.yaw].includes(r.index));
  }
  function sampleGamepad(pad, limits, mapping) {
    const invalid = {valid:false,neutral:false,stop:false,command:{vx:0,vy:0,wz:0}};
    if (!pad || !pad.connected || !pad.axes || pad.axes.length < 4 ||
        !pad.buttons || pad.buttons.length < 8 || !validateSettings(limits)) return invalid;
    const m = mapping || (pad.mapping==='standard' ? {device:deviceKey(pad),x:0,y:1,yaw:2,xSign:1,ySign:1,yawSign:1,rt:{kind:'button',index:7,rest:0,full:1},stop:1} : null);
    if (!validateMapping(pad,m) || !Array.from(pad.axes).every(v=>finite(v,-1,1))) return invalid;
    const axes = [pad.axes[m.x]*m.xSign,pad.axes[m.y]*m.ySign,pad.axes[m.yaw]*m.yawSign];
    const raw = m.rt.kind==='button' ? pad.buttons[m.rt.index]?.value : pad.axes[m.rt.index];
    if (!finite(raw,m.rt.kind==='button'?0:-1,1)) return invalid;
    const rt = Math.max(0,Math.min(1,(raw-m.rt.rest)/(m.rt.full-m.rt.rest))), b = pad.buttons[m.stop];
    if (!axes.every(v => finite(v,-1,1)) || !finite(rt,0,1) || !b || typeof b.pressed !== 'boolean' || !finite(b.value,0,1)) return invalid;
    const radial = Math.min(1, Math.hypot(axes[0],axes[1]));
    const scale = radial > .12 ? (radial-.12)/(.88 * Math.hypot(axes[0],axes[1])) : 0;
    const yaw = Math.abs(axes[2]) <= .12 ? 0 : Math.sign(axes[2])*(Math.abs(axes[2])-.12)/.88;
    const throttle = rt <= .05 ? 0 : (rt-.05)/.95;
    const stop = b.pressed || b.value > .5;
    const command = scaleIntent({vx:-axes[1]*scale*throttle,vy:-axes[0]*scale*throttle,wz:-yaw*throttle},limits);
    return {valid:true, neutral:radial <= .12 && Math.abs(axes[2]) <= .12 && rt <= .05 && !stop,
      stop, throttle, command:stop ? {vx:0,vy:0,wz:0} : command};
  }
  root.MobileControlInput = {validateSettings,scaleIntent,sampleGamepad,deviceKey,validateMapping};
})(globalThis);
