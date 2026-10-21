import {readFile} from 'node:fs/promises';
import assert from 'node:assert/strict';
import {createSimulation} from '../web/src/simulation.js';
const root=new URL('../',import.meta.url);
const sim=await createSimulation(async p=>new Uint8Array(await readFile(new URL(p,root))));
try {
  const id=(type,n)=>sim.mj.mj_name2id(sim.model,sim.mj.mjtObj['mjOBJ_'+type].value,n);
  const torso=id('BODY','torso_link4');
  const hands=['right','left'].map(side=>({shoulder:id('BODY',side+'_arm_link1'),hand:id('SITE',side==='right'?'grasp_site':'left_grasp_site')}));
  const velocities=['base_slide_x','base_slide_y'].map(n=>sim.model.jnt_dofadr[id('JOINT',n)]);
  for(const mode of ['home','desk','sofa']) {
    sim.start(mode,{shelfAvailable:true});
    let samples=0,reached=false;
    for(let i=0;i<80000&&sim.running;i++) {
      sim.step();
      if(sim.state.status.startsWith('靠近')&&Math.hypot(...velocities.map(v=>sim.data.qvel[v]))>.025&&i%25===0) {
        assert.ok(sim.data.xmat[torso*9+8]>.99,mode+': 空载行走时躯干应直立');
        for(const {shoulder,hand} of hands) assert.ok(sim.data.xpos[shoulder*3+2]-sim.data.site_xpos[hand*3+2]>.15,mode+': 空载行走时双手应低于肩部');
        assert.ok(sim.contacts().minDistance>-.005,mode+': 行走不能穿透家具');
        samples++;
      }
      if(sim.state.status.startsWith('到位后抬臂')) {
        assert.ok(Math.hypot(...velocities.map(v=>sim.data.qvel[v]))<.04,mode+': 停车后才能抬臂');
        reached=true;break;
      }
    }
    assert.equal(sim.state.error,'');assert.ok(reached,mode+': 必须到达物品旁');
    assert.ok(samples>20,mode+': 必须检查实际移动中的多个采样');
    console.log('PASS:',mode,'actual walking posture samples:',samples,'; stopped before reaching');
  }
}finally{sim.dispose();}
