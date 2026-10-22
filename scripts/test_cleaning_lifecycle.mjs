import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url),mode=process.argv[2]??'sweep';
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try{
 if(process.argv.includes('--near'))sim.config.startBase=sim.config.dustpan.base.slice();
 sim.start(mode);let label='',minimumDistance=0,minimumContact=null,graspSnapshot=null;
 const site=sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_SITE.value,'grasp_site');
 const handPose=()=>({position:Array.from(sim.data.site_xpos.slice(site*3,site*3+3)),rotation:Array.from(sim.data.site_xmat.slice(site*9,site*9+9))});
 for(let n=0;n<900000&&sim.running;n++){
  sim.step();
  if(n%100===0){const c=sim.contacts();if(c.minDistance<minimumDistance){minimumDistance=c.minDistance;minimumContact={stage:sim.status,pair:c.minPair,time:sim.data.time};}}
  if(label!==sim.status){label=sim.status;console.log(sim.data.time.toFixed(1),label,sim.state.error,sim.state.cleaned);if(label==='提起簸箕')graspSnapshot={hand:handPose(),object:sim.bodyPosition('dustpan'),rotation:Array.from(sim.data.xmat.slice(sim.bodies.dustpan*9,sim.bodies.dustpan*9+9))};}
 }
 const warnings=[];const ws=sim.data.warning;for(let i=0;i<ws.size();i++)warnings.push(ws.get(i).number);
 const toolMetrics=Object.fromEntries(['dustpan','broom'].map(name=>{const b=sim.bodies[name],v=sim.model.body_dofadr[b];return [name,{upright:sim.data.xmat[b*9+8],rotation:Array.from(sim.data.xmat.slice(b*9,b*9+9)),velocity:Array.from(sim.data.qvel.slice(v,v+6)),contacts:sim.contacts(name)}]}));
 const result={mode,debris:sim.config.debris.map(d=>({name:d.name,position:sim.bodyPosition(d.name)})),hand:handPose(),graspSnapshot,toolMetrics,state:sim.state,history:sim.history,minimumDistance,minimumContact,warnings,simSeconds:sim.data.time};
 await mkdir(new URL('evidence/tool-lifecycle/',root),{recursive:true});await writeFile(new URL('evidence/tool-lifecycle/'+mode+'.json',root),JSON.stringify(result,null,2));
 assert.equal(sim.status,'完成',sim.state.error+' '+JSON.stringify(sim.state.planning.lastCollision));
 assert.equal(sim.state.toolsReturned,true);assert.equal(sim.state.toolLocked,false);assert.equal(sim.state.panLocked,false);assert.equal(sim.state.twoHandSweep.leftSupporting,false);
 assert.ok(sim.state.checks.filter(c=>c.object==='dustpan'&&c.lift>.05&&c.hold>=1).length===2);
 assert.ok(sim.state.checks.some(c=>c.object==='broom'&&c.lift>.05&&c.hold>=1),'broom must actually be picked up and carried');
 assert.ok(minimumDistance>-.005,JSON.stringify(minimumContact)+' '+minimumDistance);assert.ok(warnings.every(x=>x===0));
 if(mode==='sweep'){assert.ok(sim.state.cleaned===sim.state.debrisTotal);assert.ok(sim.state.twoHandSweep.dualGripSeconds>2);}
 assert.ok(Math.hypot(...sim.state.planning.base.slice(0,2).map((v,k)=>v-sim.config.startBase[k]))<.04);
 sim.reset();assert.equal(sim.state.toolsReturned,false);
 console.log('PASS:',mode,'actual dustpan pickup, transport, placement, tool storage, return and reset');
}finally{sim.dispose();}
