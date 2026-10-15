import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
import {planPath,observeObstacles} from '../web/src/planning.js';
const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try {
 assert.equal(sim.config.layout.rooms.length,7);
 assert.equal(sim.config.layout.rooms.filter(r=>r.id.startsWith('bed_')).length,3);
 assert.equal(sim.config.layout.rooms.filter(r=>r.id.startsWith('bath_')).length,2);
 const robot=new Set();const rid=sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_BODY.value,'base_link');
 for(let b=1;b<sim.model.nbody;b++){let a=b;while(a>0&&a!==rid)a=sim.model.body_parentid[a];if(a===rid)robot.add(b);}
 const obstacles=observeObstacles(sim.model,sim.data,robot,new Set(),1.35);
 for(const room of sim.config.layout.rooms) assert.ok(planPath(sim.config.startBase.slice(0,2),room.visit.slice(0,2),obstacles,.48,.08,sim.config.layout.bounds),'room must be reachable: '+room.name);
 sim.start('tour');let label='',minDistance=0,minPair=null;
 for(let i=0;i<600000&&sim.state.running;i++){
  sim.step();
  if(i%100===0){const c=sim.contacts();if(c.minDistance<minDistance){minDistance=c.minDistance;minPair=c.minPair;}}
  if(label!==sim.state.status){label=sim.state.status;console.log(sim.data.time.toFixed(1),label,sim.state.error);}
 }
 const result={state:sim.state,simSeconds:sim.data.time,minDistance,minPair,history:sim.history};
 await mkdir(new URL('evidence/home-tour/',root),{recursive:true});await writeFile(new URL('evidence/home-tour/physics.json',root),JSON.stringify(result,null,2));
 assert.equal(sim.state.status,'完成',sim.state.error);
 assert.equal(new Set(sim.state.visitedRooms).size,7);
 assert.ok(minDistance>-.005,'excessive physical penetration: '+minPair);
 assert.ok(Math.hypot(...sim.state.planning.base.slice(0,2).map((v,k)=>v-sim.config.startBase[k]))<.04);
 sim.reset();assert.equal(sim.state.visitedRooms.length,0);
 console.log('PASS: seven rooms reachable, physical tour through doorways, return and reset');
}finally{sim.dispose();}
