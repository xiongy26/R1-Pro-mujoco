import assert from 'node:assert/strict';
import {planPath,blendRotation} from '../web/src/planning.js';
const start=[0,0], goal=[2,0];
assert.deepEqual(planPath(start,goal,[]),[start,goal]);
const obstacle={x:1,y:0,hx:.2,hy:.3};
const path=planPath(start,goal,[obstacle]);
assert.ok(path?.length>2,'new obstacle must cause a detour');
for(let i=1;i<path.length;i++) for(let t=0;t<=1;t+=.01){const p=path[i].map((v,k)=>path[i-1][k]+(v-path[i-1][k])*t);assert.ok(Math.hypot(Math.max(0,Math.abs(p[0]-1)-.2),Math.max(0,Math.abs(p[1])-.3))>=.28-1e-9);}
assert.equal(planPath(start,goal,[{x:2,y:0,hx:.1,hy:.1}]),null,'occupied goal must stop');
assert.equal(planPath(start,goal,[{x:1,y:0,hx:.2,hy:5}]),null,'blocked corridor must stop');
assert.deepEqual(planPath(start,goal,[]),[start,goal],'removed obstacle restores direct route');
console.log('PASS: obstacle insertion/removal, detour clearance, occupied goal, blocked corridor');
if(process.argv.includes('--physics')) {
  const {readFile}=await import('node:fs/promises');
  const {createSimulation}=await import('../web/src/simulation.js');
  const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL('../'+p,import.meta.url))));
  sim.setSensorProvider(({time})=>({time,objects:{},obstacles:time<1?[]:[{x:0,y:.96,hx:.1,hy:.1}]}));
  sim.start('sofa');
  for(let i=0;i<1500 && sim.state.running;i++)sim.step();
  assert.equal(sim.state.running,false);assert.match(sim.state.error,/障碍/);assert.ok(sim.state.planning.sensorSamples>5);
  const stopped=Array.from(sim.data.qpos.slice(0,3));for(let i=0;i<500;i++)sim.step();
  assert.ok(Math.hypot(...stopped.map((v,k)=>v-sim.data.qpos[k]))<.03,'stopped robot must hold position');
  sim.setSensorProvider(()=>({time:-100,objects:{},obstacles:[]}));sim.start('sofa');sim.step();assert.match(sim.state.error,/过期/);
  sim.dispose();console.log('PASS: WASM sensor obstacle injection, stop/hold, stale observation rejection');
}
// A mapped room can have traversable gaps missed by the coarse grid.
const gap=planPath([0,0],[2,0],[{x:1,y:-.6775,hx:.02,hy:2.0225},{x:1,y:2.5,hx:.02,hy:.545}]);
assert.ok(gap,'must refine the grid to find a narrow but physically clear passage');
console.log('PASS: adaptive grid for narrow passage');

const halfway=blendRotation([1,0,0,0,1,0,0,0,1],[0,-1,0,1,0,0,0,0,1],.5);assert.ok(Math.abs(halfway[0]-Math.SQRT1_2)<1e-10);assert.ok(Math.abs(halfway[3]-Math.SQRT1_2)<1e-10);console.log("PASS: smooth wrist orientation interpolation");
