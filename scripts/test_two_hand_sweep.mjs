// Validate actual dual grip and brush contact in the same WASM physics as the UI.
import { readFile, mkdir, writeFile } from 'node:fs/promises';
import assert from 'node:assert/strict';
import { createSimulation } from '../web/src/simulation.js';
const root = new URL('../', import.meta.url);
const sim = await createSimulation(async p => new Uint8Array(await readFile(new URL(p, root))));
const samples = [];
let sweepSeconds = 0, bothSeconds = 0, groundSeconds = 0;
try {
  sim.start('sweep');
  for (let i = 0; i < 200000 && sim.running && sweepSeconds < 3; i++) {
    sim.step();
    if (i % 20 || !sim.state.status.includes('第 1 遍清扫')) continue;
    const left = sim.contacts('broom', 'left'), right = sim.contacts('broom');
    const dt = sim.model.opt.timestep * 20;
    sweepSeconds += dt;
    if (left.touching.every(Boolean) && right.touching.every(Boolean)) bothSeconds += dt;
    if (right.ground) groundSeconds += dt;
    samples.push({time:sim.data.time,leftForces:left.gripForces,rightForces:right.gripForces,
      broom:sim.bodyPosition('broom'),quat:Array.from(sim.data.xquat.slice(sim.bodies.broom*4,sim.bodies.broom*4+4)),leftError:sim.state.twoHandSweep.leftError,groundForce:right.groundForce,minDistance:right.minDistance});
  }
  const result = {state:sim.state,sweepSeconds,bothSeconds,groundSeconds,samples};
  const out = new URL('evidence/two-hand-sweep/', root);
  await mkdir(out,{recursive:true});await writeFile(new URL('physics.json',out),JSON.stringify(result,null,2));
  assert.equal(sim.state.error, '', sim.state.error);
  assert.ok(sim.state.checks.some(c=>c.leftGrip), 'left grip must pass real bilateral contact');
  assert.ok(sweepSeconds >= 3, 'must reach actual sweeping');
  assert.ok(bothSeconds / sweepSeconds > .8, 'both hands must keep bilateral pad forces for most of the stroke');
  assert.ok(groundSeconds > 1, 'brush must physically touch the floor');
  assert.ok(Math.max(...samples.map(s=>s.leftError)) < .03, 'left hand must follow the measured shaft');
  sim.reset();assert.equal(sim.state.twoHandSweep.leftSupporting,false);assert.equal(sim.state.twoHandSweep.dualGripSeconds,0);
  sim.start('sweep');
  for(const name of ['left_pad1','left_pad2']){const g=sim.mj.mj_name2id(sim.model,sim.mj.mjtObj.mjOBJ_GEOM.value,name);sim.model.geom_contype[g]=0;sim.model.geom_conaffinity[g]=0;}
  for(let i=0;i<200000 && sim.running;i++)sim.step();
  assert.match(sim.state.error,/左手未夹住/);assert.equal(sim.state.twoHandSweep.leftSupporting,false);
  console.log('PASS: dual grip, lift, 3 seconds of two-hand sweeping, brush contact and reset', {bothSeconds,groundSeconds});
} finally {sim.dispose();}
