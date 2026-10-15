import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try{
 const room=process.argv.find(a=>a.startsWith('--room='))?.split('=')[1];
 if(room) {sim.config.items=sim.config.items.filter(i=>i.room===room);sim.config.startBase=sim.config.items[0].base.slice();}
 const total=room?1:6;
 if(!process.argv.includes('--fault-only')) {
 sim.start('home');let label='',minDistance=0,minPair=null,minStage=null;
 for(let i=0;i<1200000&&sim.running;i++){
  sim.step();
  if(i%100===0){const c=sim.contacts();if(c.minDistance<minDistance){minDistance=c.minDistance;minPair=c.minPair;minStage=sim.status;}}
  if(label!==sim.status){label=sim.status;console.log(sim.data.time.toFixed(1),label,sim.state.error);}
 }
 const result={state:sim.state,simSeconds:sim.data.time,minDistance,minPair,minStage,history:sim.history};
 await mkdir(new URL('evidence/home-chores/',root),{recursive:true});await writeFile(new URL('evidence/home-chores/physics'+(room?'-'+room:'')+'.json',root),JSON.stringify(result,null,2));
 assert.equal(sim.status,'完成',sim.state.error);
 assert.equal(sim.state.organized,total);assert.equal(new Set(sim.state.visitedRooms).size,total);
 assert.equal(sim.state.checks.filter(c=>c.lift>.05&&c.hold>=1).length,total);
 assert.equal(sim.state.checks.filter(c=>c.destination&&c.stable&&c.upright&&c.supportForce>.05).length,total);
 assert.equal(sim.state.checks.filter(c=>c.grip&&c.forces.every(f=>f>.05)).length,total);
 const vector=sim.data.warning,warnings=[];for(let i=0;i<vector.size();i++)warnings.push(vector.get(i).number);assert.ok(warnings.every(n=>n===0));
 assert.ok(minDistance>-.005,'excessive physical penetration: '+minPair+" at "+minStage);
 sim.reset();assert.equal(sim.state.organized,0);
 console.log(`PASS: ${total} rooms, actual lift/hold/carry/release and supported stable placement, return/reset`);
 }
 sim.config.startBase=sim.config.items.find(i=>i.room).base.slice();
 for(const name of ['right_pad1','right_pad2']) {const g=sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_GEOM.value,name);sim.model.geom_contype[g]=0;sim.model.geom_conaffinity[g]=0;}
 sim.start('home');for(let i=0;i<100000&&sim.running;i++)sim.step();
 assert.ok(sim.state.error);assert.equal(sim.state.organized,0);assert.equal(sim.state.checks.filter(c=>c.lift).length,0);
 console.log('PASS: missing physical grasp contacts stop household task without completing chores');
}finally{sim.dispose();}
