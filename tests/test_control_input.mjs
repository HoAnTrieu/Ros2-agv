import {test, expect} from 'bun:test';
import fs from 'node:fs';
import vm from 'node:vm';
const file='Tier3_RaspberryPi_Robot/robot/mobile_teleop/static/control_input.js';
const context={}; vm.createContext(context);
if(fs.existsSync(file)) vm.runInContext(fs.readFileSync(file,'utf8'), context);
const api=()=>{expect(context.MobileControlInput).toBeDefined();return context.MobileControlInput;};
const limits={vx:.15,vy:.30,wz:.20};
const pad=(axes=[0,0,0,0],rt=0)=>({connected:true,mapping:'standard',axes,buttons:Array.from({length:17},(_,i)=>({value:i===7?rt:0,pressed:false}))});
test('device-bound empty mapping supports verified button and axis RT, rejects unknown and foreign profiles',()=>{
 const a=api(),p={...pad(),id:'GAMESIR GameSir-G8',mapping:''};
 const m={device:a.deviceKey(p),x:0,y:1,yaw:2,xSign:1,ySign:1,yawSign:1,rt:{kind:'button',index:7,rest:0,full:1},stop:1};
 expect(a.sampleGamepad(p,limits,m).neutral).toBe(true);
 p.axes=[0,-1,-1,0];p.buttons[7].value=1;
 expect(a.sampleGamepad(p,limits,m).command.vx).toBeCloseTo(.15);
 expect(a.sampleGamepad(p,limits,m).command.wz).toBeCloseTo(.2);
 p.buttons[7].value=0;expect(a.sampleGamepad(p,limits,m).command.vx).toBe(0);
 expect(a.sampleGamepad(p,limits,{...m,device:'other'}).valid).toBe(false);
 expect(a.sampleGamepad(p,limits,{...m,stop:7}).valid).toBe(false);
 expect(a.sampleGamepad(p,limits,{...m,yaw:0}).valid).toBe(false);
 const q={...p,axes:[0,0,0,-1]};const axis={...m,rt:{kind:'axis',index:3,rest:-1,full:1}};
 expect(a.sampleGamepad(q,limits,axis).neutral).toBe(true);
 q.axes=[0,-1,0,1];expect(a.sampleGamepad(q,limits,axis).command.vx).toBeCloseTo(.15);
 q.axes[3]=-1;expect(a.sampleGamepad(q,limits,axis).command.vx).toBe(0);
});
test('independent axes and planar bound preserve direction',()=>{
 const a=api();expect(a.scaleIntent({vx:1,vy:0,wz:1},limits)).toEqual({vx:.15,vy:0,wz:.2});
 const v=a.scaleIntent({vx:1,vy:1,wz:0},limits);expect(Math.hypot(v.vx,v.vy)).toBeCloseTo(.3);expect(v.vy/v.vx).toBeCloseTo(2);
});
test('RT zero half full gates all axes and uses correct signs',()=>{
 const a=api();expect(a.sampleGamepad(pad([0,-1,-1,0],0),limits).command).toEqual({vx:0,vy:0,wz:0});
 const half=a.sampleGamepad(pad([0,-1,-1,0],.525),limits);expect(half.command.vx).toBeCloseTo(.075);expect(half.command.wz).toBeCloseTo(.1);
 expect(a.sampleGamepad(pad([-1,0,0,0],1),limits).command.vy).toBeCloseTo(.3);
 expect(a.sampleGamepad(pad([0,-1,0,0],1),limits).command.vx).toBeCloseTo(.15);
});
test('deadzone neutral and B stop',()=>{
 const a=api();expect(a.sampleGamepad(pad([.1,.01,.1,0],.04),limits).neutral).toBe(true);
 const p=pad();p.buttons[1].pressed=true;expect(a.sampleGamepad(p,limits).stop).toBe(true);
});
test('bad samples fail closed',()=>{
 const a=api();for(const p of [null,{...pad(),mapping:''},{...pad(),connected:false},pad([NaN,0,0,0]),pad([2,0,0,0]),pad([0,0]),pad([0,0,0,0],Infinity)]) expect(a.sampleGamepad(p,limits).valid).toBe(false);
});
test('saved settings reject missing nonfinite strings negative or excessive values',()=>{
 const a=api();expect(a.validateSettings(limits)).toEqual(limits);
 for(const x of [null,{}, {...limits,vx:'0.1'}, {...limits,vy:NaN},{...limits,wz:.46},{...limits,vx:-1},{...limits,vy:.31}])expect(a.validateSettings(x)).toBeNull();
});
