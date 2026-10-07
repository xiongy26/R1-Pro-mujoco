import loadMujoco from '../vendor/mujoco/mujoco.js';

export async function createSimulation(read, onProgress = () => {}) {
  const mj = await loadMujoco();
  const [xml, manifest, config] = await Promise.all(['home.xml', 'assets.json', 'poses.json'].map(async file => {
    const text = new TextDecoder().decode(await read('web/model/' + file));
    return file.endsWith('.json') ? JSON.parse(text) : text;
  }));
  const vfs = new mj.MjVFS();
  let downloaded = 0;
  for (let i = 0; i < manifest.length; i += 6) {
    await Promise.all(manifest.slice(i, i + 6).map(async asset => {
      vfs.addBuffer(asset.vfs, await read(asset.url.slice(1)));
      onProgress(++downloaded / manifest.length);
    }));
  }
  let model;
  try { model = mj.MjModel.from_xml_string(xml, vfs); } finally { vfs.delete(); }
  const data = new mj.MjData(model);
  const id = (type, name) => {
    const result = mj.mj_name2id(model, mj.mjtObj['mjOBJ_' + type].value, name);
    if (result < 0) throw Error('模型缺少 ' + name);
    return result;
  };
  const joints = {}, act = {};
  for (const name of [...Object.keys(config.home), 'base_slide_x', 'base_slide_y', 'base_hinge_z']) {
    const joint = id('JOINT', name);
    joints[name] = { q: model.jnt_qposadr[joint], v: model.jnt_dofadr[joint] };
    act[name] = id('ACTUATOR', 'act_' + name);
  }
  const bodies = Object.fromEntries([...config.items, ...config.debris, { name: 'broom' }].map(item => [item.name, id('BODY', item.name)]));
  const pads = [id('GEOM', 'right_pad1'), id('GEOM', 'right_pad2')];
  const shaft = id('GEOM', 'broom_shaft'), head = id('GEOM', 'broom_head'), floor = id('GEOM', 'floor');
  const toolSite = id('SITE', 'broom_grip'), handSite = id('SITE', 'grasp_site');
  const toolLock = id('EQUALITY', 'tool_grip_lock'), toolHand = id('BODY', 'right_gripper_link');
  let toolLocked = false;
  function setToolLock(enabled) {
    // 3.13 的 eq_active 布尔视图 getter 未注册；用原生状态 API 设置。
    const values = new Float64Array(model.neq);
    values[toolLock] = enabled ? 1 : 0;
    mj.mj_setState(model, data, values, mj.mjtState.mjSTATE_EQ_ACTIVE.value);
    toolLocked = enabled;
  }
  function lockTool() {
    const delta = bodyPosition('broom').map((v, k) => v - data.xpos[toolHand * 3 + k]);
    const r = data.xmat.slice(toolHand * 9, toolHand * 9 + 9);
    const pos = [0, 1, 2].map(k => r[k] * delta[0] + r[3 + k] * delta[1] + r[6 + k] * delta[2]);
    const a = Array.from(data.xquat.slice(toolHand * 4, toolHand * 4 + 4));
    const b = Array.from(data.xquat.slice(bodies.broom * 4, bodies.broom * 4 + 4));
    a[1] *= -1; a[2] *= -1; a[3] *= -1;
    const q = [a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
      a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
      a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
      a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]];
    model.eq_data.set([...pos, ...q], toolLock * 11 + 3);
    setToolLock(true);
  }
  const objectGeoms = Object.fromEntries(config.items.map(item => [item.name, id('GEOM', item.name + '_geom')]));
  objectGeoms.broom = id('GEOM', 'broom_handle');
  const forceBuffer = new mj.DoubleBuffer(6);
  const bodyPosition = name => Array.from(data.xpos.slice(bodies[name] * 3, bodies[name] * 3 + 3));
  const base = (pose) => Object.fromEntries(['base_slide_x', 'base_slide_y', 'base_hinge_z'].map((name, i) => [name, pose[i]]));
  const grip = q => ({ right_gripper_finger_joint1: q, right_gripper_finger_joint2: q });
  let targets, sequence = [], index = -1, elapsed = 0, from = {}, mode = 'sweep', status = '待命', running = false, error = '';
  let lifted = 0, hold = 0, toolGroundSeconds = 0, itemLift = 0, itemHold = 0, active = null, checks = [], completed = [];
  const history = [];
  const initials = {};

  function contacts(name = active) {
    const touching = [false, false];
    let minDistance = 0, minPair = null, ground = false, groundForce = 0;
    const gripForces = [0, 0];
    const target = objectGeoms[name];
    // Embind 的向量 getter 创建拥有堆内存的包装；一次读取并显式释放。
    const vector = data.contact;
    try { for (let i = 0; i < data.ncon; i++) {
      const c = vector.get(i);
      try {
        if (c.dist < minDistance) {
          minDistance = c.dist;
          minPair = [c.geom1, c.geom2].map(g => mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM.value, g)
            || mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY.value, model.geom_bodyid[g]));
        }
        mj.mj_contactForce(model, data, i, forceBuffer.GetView());
        const normal = Math.max(0, forceBuffer.GetView()[0]);
        for (let k = 0; k < 2; k++) {
          if ((c.geom1 === pads[k] && c.geom2 === target) || (c.geom2 === pads[k] && c.geom1 === target)) {
            gripForces[k] += normal;
            if (normal > .05) touching[k] = true;
          }
        }
        if ((c.geom1 === head && c.geom2 === floor) || (c.geom2 === head && c.geom1 === floor)) {
          groundForce += normal;
          if (normal > .05) ground = true;
        }
      } finally { c.delete(); }
    } } finally { vector.delete(); }
    return { touching, minDistance, minPair, ground, groundForce, gripForces };
  }

  function cleanedCount() {
    return config.debris.filter(item => {
      const p = bodyPosition(item.name);
      return p[1] > .62 && p[1] < 1.18 && p[0] > .68 && p[0] < 1.28 && p[2] < .13;
    }).length;
  }

  function reset() {
    mj.mj_resetData(model, data);
    toolLocked = false;
    targets = { ...config.home, ...base(config.startBase) };
    for (const [name, value] of Object.entries(targets)) {
      data.qpos[joints[name].q] = value;
      data.ctrl[act[name]] = value;
    }
    mj.mj_forward(model, data);
    for (const name of Object.keys(bodies)) initials[name] = bodyPosition(name);
    running = false; index = -1; elapsed = 0; status = '待命'; error = ''; active = null;
    lifted = hold = itemLift = itemHold = toolGroundSeconds = 0; completed = []; checks = []; history.length = 0;
  }

  function add(label, duration, target = {}, extra = {}) { sequence.push({ label, duration, target, ...extra }); }
  function navigation(label, pose, duration = 5) { add(label, duration, base(pose)); }

  function buildSweep() {
    const p = config.plans.broom, home = config.broom.base;
    navigation('前往扫帚旁', home, 6);
    add('张开夹爪，对准扫帚手柄', 4, { ...p.above, ...grip(.05) }, { object: 'broom' });
    add('抓取手柄', 3, p.grasp);
    add('跟随手柄，修正夹持位置', 2, {}, { alignTool: true });
    add('握紧扫帚', 2, grip(.008), { check: 'grip' });
    path('提起扫帚', 3, p.liftPath, { carrying: true });
    add('确认扫帚握稳', 1.2, {}, { carrying: true, check: 'lift' });
    for (let pass = 0; pass < 3; pass++) {
      const offset = [0, -.10, .05][pass];
      const strip = [home[0] + offset, home[1], 0];
      if (pass) navigation('调整清扫位置，覆盖边缘碎屑', strip, 3);
      path('刷头贴地', 3, p.downPath);
      navigation(`第 ${pass + 1} 遍清扫，将碎屑推向簸箕`, [strip[0], .93, 0], 15);
      sequence.at(-1).sweeping = true;
      add('将碎屑扫入簸箕', 2, {}, { sweeping: true });
      path('抬起扫帚，避免回程带回碎屑', 3, p.raisePath);
      navigation('回到清扫起点', strip, 13);
    }
    path('放回扫帚', 3, [...p.liftPath.slice(0, -1).reverse(), p.grasp]);
    add('松开手柄', 2, grip(.05));
    path('撤开夹爪，保持扫帚稳定', 3, p.retreatPath);
    add('收臂', 4, config.home);
    navigation('返回待命区', config.startBase, 5);
    sequence.at(-1).check = 'sweep';
  }

  function path(label, seconds, points, extra = {}) {
    for (const target of points) add(label, seconds / points.length, target, extra);
  }

  function buildTidy(area) {
    if (area === 'sofa') navigation('绕过茶几，进入沙发前通道', [0, .96, 0], 7);
    for (const item of config.items.filter(x => x.area === area)) {
      const p = config.plans[item.name];
      navigation(`靠近${area === 'desk' ? '桌面' : '沙发'}上的${item.label}`, item.base, 6);
      add(`对准${item.label}`, 4, { ...p.above, ...grip(.05) }, { object: item.name });
      add(`接近${item.label}`, 3, p.grasp);
      add(`夹持${item.label}`, 2, grip(item.close), { check: 'grip' });
      path(`提起${item.label}`, 4, p.liftPath, { carrying: true });
      add('确认物品抓稳', 1.2, {}, { carrying: true, check: 'lift' });
      if (area === 'sofa') {
        navigation(`将${item.label}搬向收纳篮`, item.destBase, 10);
        sequence.at(-1).carrying = true;
      }
      path(area === 'desk' ? '移向桌面收纳托盘' : '对准收纳篮', 6, p.transferPath, { carrying: true });
      path(area === 'desk' ? '轻放进托盘' : '放入收纳篮', 4, p.lowerPath);
      add('松开夹爪', 2, grip(.05));
      add('抬臂，等待物品稳定', 3, p.placeAbove, { check: 'place', item });
      add('收臂，准备下一件', 4, config.home);
    }
    navigation('整理完成，返回待命区', config.startBase, 8);
  }

  function start(selected = 'sweep') {
    if (!['sweep', 'desk', 'sofa', 'all'].includes(selected)) throw Error('未知任务 ' + selected);
    reset(); mode = selected; sequence = [];
    if (mode === 'sweep' || mode === 'all') buildSweep();
    if (mode === 'desk' || mode === 'all') buildTidy('desk');
    if (mode === 'sofa' || mode === 'all') buildTidy('sofa');
    running = true; next();
  }

  function fail(message) {
    error = message; status = '任务停止'; running = false;
    history.push({ time: data.time, label: message });
  }

  function next() {
    index++; elapsed = 0; from = { ...targets };
    if (index >= sequence.length) { running = false; status = '完成'; active = null; return; }
    const stage = sequence[index];
    if (stage.label === '松开手柄') setToolLock(false);
    if (stage.object) { active = stage.object; itemLift = itemHold = 0; }
    status = stage.label;
    if (history.at(-1)?.label !== status) history.push({ time: data.time, label: status });
  }

  function checkStage(stage) {
    if (stage.check === 'grip' && !contacts().touching.every(Boolean)) return fail(`抓取失败：${active}缺少双侧接触`);
    if (stage.check === 'grip' && active === 'broom' && config.toolGripAssist) lockTool();
    if (stage.check === 'lift') {
      if (itemLift < .05 || (active !== 'broom' && itemHold < 1)) return fail('抓取失败：未实际抬升并保持');
      checks.push({ object: active, lift: itemLift, hold: itemHold });
    }
    if (stage.check === 'sweep') {
      if (cleanedCount() < 8 || toolGroundSeconds < 2) return fail(`清扫未通过：簸箕收集 ${cleanedCount()}/${config.debris.length}`);
      checks.push({ object: 'floor', collected: cleanedCount(), groundSeconds: toolGroundSeconds });
    }
    if (stage.check === 'place') {
      const item = stage.item, p = bodyPosition(item.name);
      const distance = Math.hypot(p[0] - item.target[0], p[1] - item.target[1]);
      const stable = Math.hypot(...Array.from(data.qvel.slice(model.body_dofadr[bodies[item.name]], model.body_dofadr[bodies[item.name]] + 3))) < .04;
      const valid = item.area === 'desk' ? distance < .08 && Math.abs(p[2] - item.target[2]) < .035 : p[0] > -.24 && p[0] < .24 && p[1] > 1.72 && p[1] < 2.20 && p[2] > .54 && p[2] < .75;
      if (!valid || !stable) return fail(`整理未通过：${item.label}未稳定放入收纳区`);
      completed.push(item.name);
      checks.push({ object: item.name, destination: p, stable });
    }
    if (running) next();
  }

  let sample = 0;
  function step() {
    const stage = running ? sequence[index] : null;
    if (stage) {
      elapsed += model.opt.timestep;
      const t = Math.min(1, elapsed / stage.duration), s = t * t * t * (10 - 15 * t + 6 * t * t);
      for (const [name, value] of Object.entries(stage.target)) targets[name] = from[name] + (value - from[name]) * s;
      // 扫帚可在接近时微微倾斜，夹持前根据实际手柄位置校正底座。
      if (stage.alignTool) {
        for (const [axis, name] of [[0, 'base_slide_x'], [1, 'base_slide_y']]) {
          const delta = data.site_xpos[toolSite * 3 + axis] - data.site_xpos[handSite * 3 + axis];
          targets[name] += Math.max(-.04, Math.min(.04, delta)) * .008;
        }
      }
    }
    for (const [name, value] of Object.entries(targets)) {
      const a = act[name], v = joints[name].v, kp = model.actuator_gainprm[a * 10];
      const ff = (data.qfrc_bias[v] - data.qfrc_gravcomp[v]) / kp;
      data.ctrl[a] = Math.max(model.actuator_ctrlrange[a * 2], Math.min(model.actuator_ctrlrange[a * 2 + 1], value + ff));
    }
    mj.mj_step(model, data);
    if (sample++ % 25 === 0 && !Array.from(data.qpos).every(Number.isFinite)) return fail('物理状态异常');
    if (!running) return;
    if (stage.carrying && active) {
      const p = bodyPosition(active), dz = p[2] - initials[active][2];
      itemLift = Math.max(itemLift, dz); lifted = Math.max(lifted, dz);
      if (dz > .05) { itemHold += model.opt.timestep; hold = Math.max(hold, itemHold); } else itemHold = 0;
      if (elapsed > 1 && stage.label.includes('搬向') && dz < .05) return fail('搬运失败：物品滑落');
    }
    if (stage.sweeping && sample % 20 === 0 && contacts('broom').ground) toolGroundSeconds += model.opt.timestep * 20;
    if (elapsed >= stage.duration) checkStage(stage);
  }

  reset();
  return {
    mj, model, data, config, bodies, joints, act, start, reset, step, contacts, bodyPosition, history,
    get state() {
      return { mode, running, status, error, index, active, progress: index < 0 ? 0 : Math.min(1, (index + (running ? elapsed / sequence[index].duration : 0)) / sequence.length),
        lifted, hold, cleaned: cleanedCount(), debrisTotal: config.debris.length, organized: completed.length,
        completed: [...completed], checks: [...checks], toolGroundSeconds,
        toolGripAssist: config.toolGripAssist, toolLocked };
    },
    dispose() { forceBuffer.delete(); data.delete(); model.delete(); },
  };
}
