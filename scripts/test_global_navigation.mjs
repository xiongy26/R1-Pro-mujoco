import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url),sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try{
 let minDistance=0;
 const source=sim.bodyPosition('chore_bed_a');
 const snapshot=Array.from(sim.data.qpos);
 for(const p of [[99,99],[NaN,0],[.0,9.15]])assert.throws(()=>sim.navigateTo(p));
 assert.deepEqual(Array.from(sim.data.qpos),snapshot,'invalid navigation must preserve world');
 for(const target of ['kitchen','bath_a','bath_b','bed_c','bed_b','bed_a','living','balcony','station','home']){
  const goal=sim.navigateTo(target);assert.throws(()=>sim.navigateTo('home'),/当前任务/);
  const time=sim.data.time;let count=0;
  while(sim.running&&count++<180000){sim.step();if(count%100===0)minDistance=Math.min(minDistance,sim.contacts().minDistance);}
  console.log(target,sim.state.status,sim.state.error);
  assert.equal(sim.state.error,'');assert.equal(sim.running,false);
  assert.ok(sim.data.time>time);assert.ok(Math.hypot(...sim.state.planning.base.slice(0,2).map((v,k)=>v-goal[k]))<.04);
 }
 assert.ok(Math.hypot(...sim.bodyPosition('chore_bed_a').map((v,k)=>v-source[k]))<.002);
 assert.ok(minDistance>-.005);
 await mkdir(new URL('evidence/global-navigation/',root),{recursive:true});await writeFile(new URL('evidence/global-navigation/physics.json',root),JSON.stringify({state:sim.state,minDistance,history:sim.history},null,2));
 console.log('PASS: all eight areas, tool station, return, invalid/busy goals, persistent world');
}finally{sim.dispose();}
