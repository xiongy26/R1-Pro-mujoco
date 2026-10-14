// 逐帧记录次卧杯（chore_bed_b）对准/接近/夹持阶段的手与杯体状态，定位穿透来源。
import { readFile, writeFile } from 'node:fs/promises';
import { createSimulation } from '../../web/src/simulation.js';

const root = new URL('../../', import.meta.url);
const sim = await createSimulation(async path => new Uint8Array(await readFile(new URL(path, root))));
const mj = sim.mj, model = sim.model, data = sim.data;
const site = model.site('grasp_site').id;
const cupName = 'chore_bed_b';
const padGeoms = new Set(['right_pad1','right_pad2'].map(n=>model.geom(n).id));
const padBodies = new Set([...padGeoms].map(g=>model.geom_bodyid[g]));
const jid = n => mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT.value, n);
const jadr = n => model.jnt_qposadr[jid(n)];
const names = ['torso_joint1','torso_joint2','torso_joint3','torso_joint4',
  ...[1,2,3,4,5,6,7].map(i=>`right_arm_joint${i}`),
  'right_gripper_finger_joint1','right_gripper_finger_joint2'];

sim.start('home', {shelfAvailable: true});
let lastLabel = '', log = [];
for (let i = 0; i < 620000 && sim.running; i++) {
  sim.step();
  const label = sim.state.status;
  const inBedB = /次卧/.test(label);
  if (inBedB && (label !== lastLabel || i % 50 === 0)) {
    const s = Array.from(data.site_xpos.slice(site*3,site*3+3));
    const c = sim.bodyPosition(cupName);
    log.push({t:+data.time.toFixed(2), label, site:s.map(v=>+v.toFixed(3)), cup:c.map(v=>+v.toFixed(3)),
      dz:+(s[2]-c[2]).toFixed(3), dxy:+Math.hypot(s[0]-c[0],s[1]-c[1]).toFixed(3),
      q:names.map(n=>+data.qpos[jadr(n)].toFixed(2)), base: sim.state.planning.base.map(v=>+v.toFixed(2))});
  }
  lastLabel = label;
  if (!sim.running || sim.state.error) break;
}
await writeFile(new URL('../bedb_trace.json', import.meta.url), JSON.stringify({error: sim.state.error, organized: sim.state.organized, log}, null, 1));
console.log('error:', sim.state.error, 'organized:', sim.state.organized, 'entries:', log.length);
