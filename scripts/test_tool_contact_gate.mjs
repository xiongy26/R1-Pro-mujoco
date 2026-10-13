import {readFile,mkdir,writeFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try {
 sim.config.startBase=sim.config.dustpan.base.slice();sim.start('tools');
 for(const name of ['right_pad1','right_pad2']) {const g=sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_GEOM.value,name);sim.model.geom_contype[g]=0;sim.model.geom_conaffinity[g]=0;}
 for(let i=0;i<60000&&sim.running;i++)sim.step();
 assert.match(sim.state.error,/dustpan缺少双侧接触/);assert.equal(sim.state.panLocked,false);assert.equal(sim.state.toolsReturned,false);
 assert.ok(!sim.history.some(s=>s.label==='提起簸箕'));
 await mkdir(new URL('evidence/tool-lifecycle/',root),{recursive:true});await writeFile(new URL('evidence/tool-lifecycle/missing-contact.json',root),JSON.stringify({state:sim.state,history:sim.history},null,2));
 console.log('PASS: missing physical pad contact stops pickup and never enables dustpan grip assist');
} finally {sim.dispose();}
