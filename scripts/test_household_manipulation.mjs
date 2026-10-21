// Actual WASM physics: three grasps, lifts and stable placements in each household task.
import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try {
 for(const mode of (process.argv.slice(2).length?process.argv.slice(2):['desk','sofa'])) {
  assert.ok(['desk','sofa'].includes(mode));
  sim.start(mode,{shelfAvailable:true});
  let label='',minimumDistance=0,minimumPair=null;const stages=[];
  for(let i=0;i<600000&&sim.running;i++) {
   sim.step();
   if(i%100===0) {
    assert.ok(Array.from(sim.data.qpos).every(Number.isFinite),'finite physical state');
    const c=sim.contacts();
    if(c.minDistance<minimumDistance){minimumDistance=c.minDistance;minimumPair=c.minPair;}
   }
   if(label!==sim.status){label=sim.status;console.log(mode,sim.data.time.toFixed(1),label);stages.push({time:sim.data.time,state:sim.state,qpos:Array.from(sim.data.qpos)});}
  }
  const result={state:sim.state,minimumDistance,minimumPair,stages};
  await mkdir(new URL('evidence/household-manipulation/',root),{recursive:true});
  await writeFile(new URL(`evidence/household-manipulation/${mode}.json`,root),JSON.stringify(result,null,2));
  assert.equal(sim.status,'完成',sim.state.error);
  assert.equal(sim.state.organized,3);
  assert.ok(minimumDistance>-.005,'excessive penetration: '+minimumPair);
  for(const item of sim.config.items.filter(i=>i.area===mode)) {
   assert.ok(sim.state.checks.some(c=>c.object===item.name&&c.lift>.05&&c.hold>=1),'actual lift and hold: '+item.name);
   assert.ok(sim.state.checks.some(c=>c.object===item.name&&c.destination&&c.stable),'stable physical placement: '+item.name);
   const v=sim.model.body_dofadr[sim.bodies[item.name]];
   assert.ok(Math.hypot(...sim.data.qvel.slice(v,v+3))<.04,'settled object: '+item.name);
  }
  console.log('PASS:',mode,'three physical grasps, lifts, stable placements and return');
 }
}finally{sim.dispose();}
