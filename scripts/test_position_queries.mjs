import {readFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url);
const s=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
const a=new s.mj.MjData(s.model),b=new s.mj.MjData(s.model);
function contacts(d){const v=d.contact,rows=[];try{for(let i=0;i<d.ncon;i++){const c=v.get(i);try{rows.push([c.geom1,c.geom2,c.dist]);}finally{c.delete();}}}finally{v.delete();}return rows;}
try {
 for(const [x,y] of [[0,-.6],[1.5,-.1],[-.65,.4],[6,-.8],[10.8,6],[-.47,-2.847]]){
  a.qpos.set(s.data.qpos);a.qvel.fill(0);a.qpos[s.joints.base_slide_x.q]=x;a.qpos[s.joints.base_slide_y.q]=y;
  b.qpos.set(a.qpos);b.qvel.fill(0);
  s.mj.mj_forward(s.model,a);s.mj.mj_fwdPosition(s.model,b);
  assert.deepEqual(Array.from(a.site_xpos),Array.from(b.site_xpos));assert.deepEqual(Array.from(a.site_xmat),Array.from(b.site_xmat));
  assert.deepEqual(contacts(a),contacts(b));
 }
 console.log('PASS: position-only queries match full forward kinematics and collision contacts in six occupied/free fixtures');
} finally {a.delete();b.delete();s.dispose();}
