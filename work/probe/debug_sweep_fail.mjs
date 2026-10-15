// 复现 sweep 失败并打印碰撞对细节：哪些 geom、哪个机体、发生在路线哪个阶段。
import { readFile } from 'node:fs/promises';
import { createSimulation } from '../../web/src/simulation.js';

const root = new URL('../../', import.meta.url);
const sim = await createSimulation(async p => new Uint8Array(await readFile(new URL(p, root))));
sim.start('sweep', {});
let lastLabel = '';
for (let i = 0; i < 600000 && sim.running; i++) {
  sim.step();
  const label = sim.state.status;
  if (label !== lastLabel) { lastLabel = label; console.log(sim.data.time.toFixed(1), label); }
  if (sim.state.error) {
    console.log('ERROR at', sim.data.time.toFixed(1), sim.state.error);
    console.log('standProbe', JSON.stringify(globalThis.__standProbe));
    console.log('base', sim.state.planning.base, 'goal', sim.state.planning.goal);
    console.log('route len', sim.state.planning.route?.length);
    break;
  }
}
