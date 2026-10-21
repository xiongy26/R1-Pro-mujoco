import {readFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';

const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try {
  const body=n=>sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_BODY.value,n);
  const site=n=>sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_SITE.value,n);
  function checkRest() {
    const torso=body('torso_link4');
    assert.ok(sim.data.xmat[torso*9+8]>.99,'待命躯干应直立');
    for(const side of ['left','right']) {
      const shoulder=body(side+'_arm_link1');
      const hand=site(side==='right'?'grasp_site':'left_grasp_site');
      assert.ok(sim.data.xpos[shoulder*3+2]-sim.data.site_xpos[hand*3+2]>.15,'待命双手应低于肩部');
    }
    assert.ok(sim.contacts().minDistance>-.005,'待命姿态不应穿透家具');
  }
  checkRest();
  for(let i=0;i<1000;i++)sim.step();
  checkRest();
  for(const mode of ['desk','sofa','print','home','tour','sweep','tools']) {
    sim.start(mode,{shelfAvailable:true});
    checkRest();
    sim.reset();
    checkRest();
  }
  console.log('PASS: 初始及稳定待命躯干直立、双手低于肩部；7 类任务启动/重置保持自然姿态');
} finally {sim.dispose();}
