// 使用网页相同的 WASM 引擎，在物理状态中独立复核清扫与六件物品的最终位置。
import { readFile, writeFile, mkdir } from 'node:fs/promises';
import assert from 'node:assert/strict';
import { createHash } from 'node:crypto';
import { createSimulation } from '../web/src/simulation.js';

const root = new URL('../', import.meta.url);
const sim = await createSimulation(async path => new Uint8Array(await readFile(new URL(path, root))));
assert.equal(sim.model.nq, 160 + 7 * sim.config.items.filter(i=>i.room).length); assert.equal(sim.model.nu, 27);
const result = { engine: sim.mj.mj_versionString(), toolGripAssist: sim.config.toolGripAssist,
  controllerSha256: createHash('sha256').update(await readFile(new URL('web/src/simulation.js',root))).digest('hex'),
  plannerSha256: createHash('sha256').update(await readFile(new URL('web/src/planning.js',root))).digest('hex'),
  targetPerturbed:process.argv.includes('--perturb-target'),
  sceneSha256: createHash('sha256').update(await readFile(new URL('web/model/home.xml', root))).digest('hex'), tasks: {} };
const selectedModes=process.argv.slice(2).filter(x=>!x.startsWith('--'));
const modes = selectedModes.length ? selectedModes : ['all'];
for (const mode of modes) {
  sim.start(mode,{shelfAvailable:process.argv.includes('--shelf-available')});
  if(process.argv.includes('--perturb-target') && ['desk','all'].includes(mode)){const body=sim.bodies.desk_cup;const q=sim.model.jnt_qposadr[sim.model.body_jntadr[body]];sim.data.qpos[q]+=.035;sim.data.qpos[q+1]+=.025;sim.mj.mj_forward(sim.model,sim.data);}
  let minimumContact = null;
  let label = '', minimumDistance = 0, floorForcePeak = 0, floorSupportSamples = 0, bilateralSamples = 0;
  const started = Date.now();
  for (let i = 0; i < 600000 && sim.running; i++) {
    sim.step();
    if (i % 25 === 0) {
      assert.ok(Array.from(sim.data.qpos).every(Number.isFinite), 'NaN qpos');
      const c = sim.contacts();
      if(c.minDistance < minimumDistance) minimumContact={time:sim.data.time,stage:sim.state.status,pair:c.minPair};
      minimumDistance = Math.min(minimumDistance, c.minDistance);
      if (sim.state.status.includes('清扫') || sim.state.status.includes('扫入')) {
        floorForcePeak = Math.max(floorForcePeak, c.groundForce);
        if (c.groundForce > .05) floorSupportSamples++;
      }
      if (c.touching.every(Boolean)) bilateralSamples++;
    }
    if (label !== sim.state.status) { label = sim.state.status; console.log(sim.data.time.toFixed(1), label); }
  }
  if(sim.state.error) await writeFile('/tmp/r1-failed-planning.json',JSON.stringify(sim.state.planning));
  if(sim.state.error) console.error('COLLISION',sim.state.planning.lastCollision);
  if(sim.state.error) console.error('FAILED POSITIONS', Object.fromEntries([...sim.config.items,sim.config.printer.rack].map(item=>[item.name,sim.bodyPosition(item.name)])));
  assert.equal(sim.state.status, '完成', sim.state.error);
  assert.ok(minimumDistance > -.005, `接触穿透 ${minimumDistance} m ${JSON.stringify(minimumContact)}`);
  assert.ok(!sim.state.toolLocked, '任务结束应解除扫帚握持锁紧');
  // warning 是 MjData 所有的原生视图，不能 delete，否则销毁 data 时重复释放。
  const vector = sim.data.warning, warnings = [];
  for (let i = 0; i < vector.size(); i++) { const w = vector.get(i); warnings.push(w.number); }
  assert.ok(warnings.every(n => n === 0), `MuJoCo warnings: ${warnings}`);
  if (['print', 'desk', 'all'].includes(mode)) {
    assert.ok(sim.state.printer.shelfAvailable, '打印件必须安装到位');
    const p = sim.bodyPosition('printed_shelf'), target = sim.config.printer.rack.target;
    assert.ok(Math.hypot(p[0]-target[0], p[1]-target[1]) < .05);
    assert.ok(Math.abs(p[2]-target[2]) < .025);
    const shelfLift = sim.state.checks.find(c => c.object === 'printed_shelf' && c.lift);
    if(!process.argv.includes('--shelf-available')) assert.ok(shelfLift && shelfLift.lift >= .05 && shelfLift.hold >= 1, '打印件需真实抬升并保持');
  }
  const placements = {};
  for (const item of sim.config.items.filter(item => (mode === 'all' && !item.room) || mode === item.area || (mode === 'home' && item.room))) {
    const p = sim.bodyPosition(item.name);
    const address = sim.model.body_dofadr[sim.bodies[item.name]];
    const speed = Math.hypot(...sim.data.qvel.slice(address, address + 3));
    if (item.area !== 'sofa') {
      assert.ok(Math.hypot(p[0] - item.target[0], p[1] - item.target[1]) < .08, item.name);
      assert.ok(Math.abs(p[2] - item.target[2]) < .035, item.name);
    } else {
      assert.ok(p[0] > -.24 && p[0] < .24 && p[1] > 1.72 && p[1] < 2.20 && p[2] > .54 && p[2] < .75, item.name);
    }
    assert.ok(speed < .04, item.name + ' 尚未稳定');
    placements[item.name] = { position: p, speed };
  }
  const debris = sim.config.debris.map(item => ({ name: item.name, position: sim.bodyPosition(item.name) }));
  const panCenter=sim.bodyPosition('dustpan');
  const collected = debris.filter(({ position: p }) => Math.abs(p[0]-panCenter[0]) < sim.config.dustpan.innerHalfWidth && Math.abs(p[1]-panCenter[1]) < sim.config.dustpan.innerDepth/2 && p[2] < .06).length;
  if (mode === 'all' || mode === 'sweep') {
    assert.ok(collected >= 8, `簸箕最终收集 ${collected}/10`);
    assert.ok(floorSupportSamples >= 40 && floorForcePeak > .2, '刷头需要实际地面支持力');
  }
  assert.ok(bilateralSamples > 10, '必须有真实双侧接触');
  result.tasks[mode] = { ...sim.state, elapsedWallSeconds: (Date.now() - started) / 1000,
    simSeconds: sim.data.time, minimumDistance, minimumContact, floorForcePeak, floorSupportSamples, bilateralSamples,
    collected, placements, debris, warnings };
}
// 已有架子时应跳过制造和取件，仍使用物理架子收纳。
sim.start('print', {shelfAvailable: true});
for (let i=0; i<2000 && sim.running; i++) sim.step();
assert.equal(sim.state.status, '完成');
assert.ok(!sim.history.some(e => e.label.includes('逐层打印')));
result.existingShelfSkipped = true;
// 故障注入：没有指腹接触，扫帚锁紧辅助也不允许自行激活。
sim.start('sweep');
for (const name of ['right_pad1', 'right_pad2']) {
  const g = sim.mj.mj_name2id(sim.model, sim.mj.mjtObj.mjOBJ_GEOM.value, name);
  sim.model.geom_contype[g] = 0; sim.model.geom_conaffinity[g] = 0;
}
for (let i = 0; i < 50000 && sim.running; i++) sim.step();
assert.equal(sim.state.status, '任务停止'); assert.match(sim.state.error, /双侧接触/);
assert.ok(!sim.state.toolLocked);
result.missingContactFailure = sim.state.error;
sim.reset(); assert.equal(sim.data.time, 0); assert.equal(sim.state.organized, 0); assert.equal(sim.state.cleaned, 0);
await mkdir(new URL('evidence/cleaning/', root), { recursive: true });
await writeFile(new URL('evidence/cleaning/physics-result.json', root), JSON.stringify(result, null, 2));
console.log(`PASS: ${modes.join(', ')} 任务物理验收、稳定性、穿透、零警告、接触缺失停止与重置`);
sim.dispose();
