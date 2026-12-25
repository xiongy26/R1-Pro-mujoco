import { planPath, observeObstacles, blendRotation } from './planning.js';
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
  const scratch = new mj.MjData(model);
  const forwardScratch=()=>mj.mj_fwdPosition(model,scratch);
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
  const bodies = Object.fromEntries([...config.items, config.printer.rack].map(item => [item.name, id('BODY', item.name)]));
  const pads = [id('GEOM', 'right_pad1'), id('GEOM', 'right_pad2')];
  const floor = id('GEOM', 'floor'), handSite = id('SITE', 'grasp_site');
  const objectGeoms = Object.fromEntries(config.items.map(item => [item.name, id('GEOM', item.name + '_geom')]));
  objectGeoms.printed_shelf = id('GEOM', 'printed_shelf_geom');
  const supportTable=id('GEOM','shelf_table_top');
  const rackDeck=id('GEOM','printed_shelf_deck_0'), basketBottom=id('GEOM','basket_bottom');
  const forceBuffer = new mj.DoubleBuffer(6);
  const bodyPosition = name => Array.from(data.xpos.slice(bodies[name] * 3, bodies[name] * 3 + 3));
  const base = (pose) => Object.fromEntries(['base_slide_x', 'base_slide_y', 'base_hinge_z'].map((name, i) => [name, pose[i]]));
  const grip = q => ({ right_gripper_finger_joint1: q, right_gripper_finger_joint2: q });
  let targets, sequence = [], index = -1, elapsed = 0, from = {}, mode = 'home', status = '待命', running = false, error = '';
  let lifted = 0, hold = 0, itemLift = 0, itemHold = 0, active = null, checks = [], completed = [];
  const history = [];
  let visitedRooms = [];
  const payloadFrames = {};
  function rememberPayloadFrame(name) {
    const r=data.xmat.slice(bodies[name]*9,bodies[name]*9+9), hand=data.site_xmat.slice(handSite*9,handSite*9+9);
    const delta=Array.from(data.site_xpos.slice(handSite*3,handSite*3+3)).map((v,k)=>v-data.xpos[bodies[name]*3+k]);
    payloadFrames[name]={
      position:[0,1,2].map(k=>[0,1,2].reduce((v,j)=>v+r[j*3+k]*delta[j],0)),
      rotation:Array.from({length:9},(_,i)=>[0,1,2].reduce((v,k)=>v+r[k*3+Math.floor(i/3)]*hand[k*3+i%3],0))
    };
  }
  const initials = {};
  const rack = config.printer.rack;
  const rackJoint = id('JOINT', 'printed_shelf_joint');
  const rackQ = model.jnt_qposadr[rackJoint], rackV = model.jnt_dofadr[rackJoint];
  const rackGeoms = Array.from({length: model.ngeom}, (_, i) => i).filter(i => model.geom_bodyid[i] === bodies.printed_shelf);
  let printerPhase = '待命', printProgress = 0, shelfAvailable = false, rackReleased = false;
  function rackCollision(enabled) {
    for (const g of rackGeoms) { model.geom_contype[g] = enabled ? 1 : 0; model.geom_conaffinity[g] = enabled ? 1 : 0; }
  }
  function holdFabrication() {
    data.qpos.set([...rack.pos, 1, 0, 0, 0], rackQ);
    data.qvel.fill(0, rackV, rackV + 6);
  }

  function contacts(name = active) {
    const touching = [false, false];
    let minDistance = 0, minPair = null, supportForce = 0, supportContact = false;
    const gripForces = [0, 0];
    const item = config.items.find(i=>i.name===name);
    const chore = item?.room ? item : null;
    const choreSupport = chore ? id('GEOM', 'chore_'+chore.room+'_storage') : -1;
    const destinationSupport=chore ? choreSupport : item?.area==='desk' ? rackDeck : item?.area==='sofa' ? basketBottom : -1;
    const target = objectGeoms[name];
    const compoundItem=!!item;
    const isTarget=g=>g===target || (compoundItem && model.geom_bodyid[g]===bodies[name]);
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
          if ((c.geom1 === pads[k] && isTarget(c.geom2)) || (c.geom2 === pads[k] && isTarget(c.geom1))) {
            gripForces[k] += normal;
            if (normal > .05) touching[k] = true;
          }
        }
        if(destinationSupport>=0 && ((c.geom1===destinationSupport && model.geom_bodyid[c.geom2]===bodies[name])||(c.geom2===destinationSupport && model.geom_bodyid[c.geom1]===bodies[name]))) {supportForce+=normal;if(c.dist<.0015)supportContact=true;}
        if(name===rack.name && ((c.geom1===supportTable && model.geom_bodyid[c.geom2]===bodies[rack.name]) || (c.geom2===supportTable && model.geom_bodyid[c.geom1]===bodies[rack.name]))) {supportForce+=normal;if(c.dist<.0015)supportContact=true;}
      } finally { c.delete(); }
    } } finally { vector.delete(); }
    return { touching, minDistance, minPair, gripForces, supportForce, supportContact };
  }

  function rackAtTable() {
    const p=bodyPosition(rack.name);
    return Math.hypot(p[0]-rack.target[0],p[1]-rack.target[1])<.05 && Math.abs(p[2]-rack.target[2])<.025 && data.xmat[bodies.printed_shelf*9+8]>.96 && contacts(rack.name).supportContact;
  }

  function itemAtSurface(item) {
    const p=bodyPosition(item.name);
    return Math.hypot(p[0]-item.target[0],p[1]-item.target[1])<.05 && Math.abs(p[2]-item.target[2])<.035 && contacts(item.name).supportForce>.05;
  }

  function reset(available = false) {
    mj.mj_resetData(model, data);
    shelfAvailable = available; rackReleased = available;
    printerPhase = available ? '已有置物架' : '待命'; printProgress = available ? 1 : 0;
    rackCollision(available);
    if (available) data.qpos.set([...rack.target, 1, 0, 0, 0], rackQ);
    // config.home retains the calibrated IK reference; visible rest uses the upright travel pose.
    targets = { ...travelPose(), ...base(config.startBase) };
    for (const [name, value] of Object.entries(targets)) {
      data.qpos[joints[name].q] = value;
      data.ctrl[act[name]] = value;
    }
    mj.mj_forward(model, data);
    for (const name of Object.keys(bodies)) initials[name] = bodyPosition(name);
    visitedRooms = [];
    for (const key of Object.keys(payloadFrames)) delete payloadFrames[key];
    running = false; index = -1; elapsed = 0; status = '待命'; error = ''; active = null;
    lifted = hold = itemLift = itemHold = 0; completed = []; checks = []; history.length = 0;
  }

  function add(label, duration, target = {}, extra = {}) { sequence.push({ label, duration, target, ...extra }); }
  function navigation(label, pose, duration = 5) { add(label, duration, {}, { navigation: pose }); }

  function path(label, seconds, points, extra = {}) {
    for (const target of points) add(label, seconds / points.length, target, extra);
  }

  function ensureShelf() {
    add('检查收纳需求：桌面物品需要双层置物架', 1);
    if (shelfAvailable) { add('已有合适置物架，直接整理', 1); return; }
    add('发现缺少置物架，生成打印任务', 1);
    navigation('前往大型 3D 打印机，发送置物架打印指令', rack.base, 7);
    add('逐层打印双层置物架（加速模拟）', config.printer.printSeconds, {}, { printing: true });
    add('打印完成，等待热床冷却', config.printer.coolSeconds, {}, { cooling: true });
    add('先抬臂，避开打印机周围物品',3,grip(rack.gripOpen??.05),{cartesian:{item:rack,raise:true},object:rack.name});
    cart('对准打印件取件手柄',4,rack,false,.24,{object:rack.name,arc:.16}); sequence.at(-1).target=grip(rack.gripOpen??.05);
    cart('接近置物架手柄',3,rack,false,0);
    add('夹持打印出的置物架', 2, grip(rack.close), { check: 'grip' });
    cart('从热床提起置物架',4,rack,false,.25,{carrying:true,fixedPick:true});
    add('确认打印件离开热床并握稳', 1.2, {}, { carrying: true, check: 'lift' });
    navigation('将置物架搬向收纳台', rack.destBase, 6);
    sequence.at(-1).carrying = true;
    cart('对准置物架安装位置',6,rack,true,.25,{carrying:true});
    cart('将置物架放到收纳台上',4,rack,true,0,{carrying:true});
    add('松开置物架手柄', 2, grip(rack.gripOpen??.05));
    cart('撤开夹爪，确认置物架安装稳定',3,rack,true,.15,{check:'shelf',retract:true,retractDistance:.18});
    add('收臂，开始整理物品', 4, travelPose());
  }

  function cart(label, duration, item, destination, height, extra = {}) {
    add(label,duration,{}, { cartesian: { item, destination, height }, ...extra });
  }
  function buildTidy(area) {
    if (area === 'sofa') navigation('绕过茶几，进入沙发前通道', [0, .96, 0], 7);
    for (const item of config.items.filter(x => x.area === area && !completed.includes(x.name))) {
      const liftHeight=item.approachHeight ?? (item.room?.25:.42);
      navigation(`靠近${item.room ? config.layout.rooms.find(r=>r.id===item.room).name : area === 'desk' ? '桌面' : '沙发'}上的${item.label}`, item.base, 4);
      sequence.at(-1).goalObject=item;
      // Keep the arms folded throughout empty travel; reach only after the base has stopped.
      add('到位后抬臂，避开物品和家具',3,grip(.05),{cartesian:{item,raise:true},object:item.name});
      cart(`对准${item.label}`,4,item,false,liftHeight,{object:item.name,arc:.16}); sequence.at(-1).target=grip(.05);
      cart(`接近${item.label}`,3,item,false,0);
      add(`夹持${item.label}`, 2, grip(item.close), { check: 'grip' });
      cart(`提起${item.label}`,4,item,false,liftHeight,{carrying:true, fixedPick:true});
      add('确认物品抓稳', 1.2, {}, { carrying: true, check: 'lift' });
      if (item.destBase) {
        navigation(`将${item.label}搬向${item.room ? '房间收纳台' : area === 'desk' ? '打印置物架' : '收纳篮'}`, item.destBase, 4);
        sequence.at(-1).carrying = true;
      }
      cart(item.room ? '对准房间收纳台' : area === 'desk' ? '移向打印置物架' : '对准收纳篮',6,item,true,item.placeClearance??.3,{carrying:true});
      cart(item.room ? '轻放到房间收纳台' : area === 'desk' ? '轻放到置物架' : '放入收纳篮', area === 'sofa' ? 6 : 4, item, true, 0, {carrying:true}); // 篮位远、臂展接近极限：下探放慢 1.5 倍，抑制触底冲击穿透。
      add('松开夹爪', 2, grip(.05));
      cart('抬臂，等待物品稳定',3,item,true,area==='desk'?(item.placeClearance??.3):.3,{check:'place',item});
      cart('撤回夹爪，避开收纳区',4,item,true,.3,{retract:true,retractDistance:item.room?.4:.3});
      add('收臂，准备下一件', 4, travelPose());
      if(item.room) add(item.label+'已归位',1,{}, {visitRoom:item.room});
    }
    if(!config.layout.rooms.some(r=>r.id===area)) navigation('整理完成，返回待命区', config.startBase, 4);
  }

  function travelPose() {
    const travel={...config.home};
    // 行进姿态：躯干直立，双臂垂于体侧微屈肘（joint1=0 是平举前伸，需偏置下垂）。
    const fold={torso_joint1:0,torso_joint2:0,torso_joint3:0,torso_joint4:0};
    for(const side of ['left','right']){
      fold[side+'_arm_joint1']=.95;fold[side+'_arm_joint2']=side==='left'?.12:-.12;
      fold[side+'_arm_joint3']=0;fold[side+'_arm_joint4']=-1.25;fold[side+'_arm_joint5']=0;
      fold[side+'_arm_joint6']=-.15;fold[side+'_arm_joint7']=0;
    }
    for(const [n,q] of Object.entries(fold))travel[n]=q;
    return travel;
  }
  function buildTour() {
    add('收拢双臂，准备全屋巡回',3,travelPose());
    const stops=config.layout.rooms.map(room=>room.id);
    for(const roomId of stops){
      const room=config.layout.rooms.find(r=>r.id===roomId);
      navigation('前往'+room.name,room.visit.slice(),8);
      add(room.name+'：'+room.use,3,{}, {visitRoom:roomId});
    }
    navigation('全屋巡回完成，返回客厅待命区',config.startBase,8);
  }

  function start(selected = 'home', options = {}) {
    if (!['desk', 'sofa', 'all', 'print','tour','home'].includes(selected)) throw Error('未知任务 ' + selected);
    if(options.continueScene) {
      if(running) throw Error('请等待当前任务结束');
      if(active && contacts().touching.some(Boolean)) throw Error('请先完成物品归位或重置场景');
      index=-1;elapsed=0;error='';active=null;itemLift=itemHold=0;nominalBase=readBase();
    } else {reset(!!options.shelfAvailable);nominalBase=config.startBase.slice();}
    replans=0;sensorSamples=0;mapSignature=''; lastSense=-1; trackingError=0; mode = selected; sequence = [];
    // 整段任务只收臂一次；后续物品/房间的收臂阶段已保持行进姿态，重复收臂只是空等。
    if (['home','desk','sofa','all'].includes(mode)) add('收拢双臂，准备靠近物品',3,travelPose());
    if (mode === 'tour') buildTour();
    if (mode === 'home') {
      for(const room of ['kitchen','bath_a','bath_b','bed_c','bed_b','bed_a']) buildTidy(room);
      navigation('六个房间整理完成，返回客厅',config.startBase,4);
    }
    if (['print', 'desk', 'all'].includes(mode)) ensureShelf();
    if (mode === 'desk' || mode === 'all') buildTidy('desk');
    if (mode === 'sofa' || mode === 'all') buildTidy('sofa');
    running = true; next();
  }

  function navigateTo(destination) {
    if(running) throw Error('请等待当前任务结束，再指定导航目标');
    if(active && contacts().touching.some(Boolean)) throw Error('请先完成物品归位，再开始新的导航');
    const room=config.layout.rooms.find(r=>r.id===destination);
    const pose=room?.visit ?? (destination==='home'?config.startBase:destination);
    if(!Array.isArray(pose)||pose.length<2||!pose.slice(0,2).every(Number.isFinite)) throw Error('导航目标无效');
    const goal=[pose[0],pose[1],0], obstacles=observeObstacles(model,data,robotBodies,new Set(),1.35);
    if(!planPath(readBase().slice(0,2),goal.slice(0,2),obstacles,.48,.08,config.layout.bounds)) throw Error('该位置被家具占据、通道太窄或超出户型，请选择空地');
    // Preserve the current world, completed chores and object positions across trips.
    mode='navigate';sequence=[];index=-1;error='';active=null;nominalBase=readBase();
    route=[];mapSignature='';lastSense=-1;trackingError=0;
    add('收拢双臂，准备导航',3,travelPose());
    const label=room?.name ?? (destination==='home'?'待命区':'地图指定位置');
    navigation('导航前往'+label,goal,5);
    add('已到达'+label,1,{},room?{visitRoom:room.id}:{});
    running=true;next();
    return goal;
  }

  function fail(message) {
    error = message; status = '任务停止'; running = false;
    for(const n of Object.keys(targets)) targets[n]=data.qpos[joints[n].q];
    history.push({ time: data.time, label: message });
  }

  function next() {
    const previous = sequence[index];
    // 空载导航结束后把底座目标钉在实测位姿：否则残余前引/积分会让底座在抬臂时继续爬行，
    // 房间杯的标定站位被带偏，暖启动 IK 可能在洗手台/柜体边缘穿模。搬运导航不冻结，
    // 让底座在放置对准期间继续收敛到标定的 destBase。
    if (previous?.navigation && !previous.carrying) for (const n of ['base_slide_x','base_slide_y','base_hinge_z']) targets[n] = data.qpos[joints[n].q];
    index++; elapsed = 0; from = { ...targets }; settled = 0; route = []; lastSense = -1;mapSignature='';
    if (index >= sequence.length) { running = false; status = '完成'; active = null; return; }
    let stage = sequence[index];
    if (stage.navigation) nominalBase = stage.navigation.slice();
    stage.followObject = !!(stage.object || stage.label.startsWith('接近'));
    if (stage.printing) printerPhase = '打印中';
    if (stage.cooling) printerPhase = '冷却中';
    if (stage.object === rack.name) printerPhase = '取件中';
    if (stage.object) { active = stage.object; itemLift = itemHold = 0; pickPosition=null; }
    cartStart=Array.from(data.site_xpos.slice(handSite*3,handSite*3+3));
    cartRotation=Array.from(data.site_xmat.slice(handSite*9,handSite*9+9));
    if(stage.check==='grip' && active) {pickPosition=observedPosition(active);pickRotation=objectRotations[active];}
    cartIntegral=[0,0,0];baseIntegral=[0,0];yawIntegral=0;carryOffset=cartStart.map((v,k)=>v-(k<2?readBase()[k]:0));
    status = stage.label;
    if (history.at(-1)?.label !== status) history.push({ time: data.time, label: status });
  }

  function checkStage(stage) {
    if(stage.visitRoom && !visitedRooms.includes(stage.visitRoom)) visitedRooms.push(stage.visitRoom);
    if (stage.printing) { printProgress = 1; }
    if (stage.cooling) { rackReleased = true; rackCollision(true); printerPhase = '等待取件'; }
    if (stage.check === 'shelf') {
      const p = bodyPosition(rack.name), v = Math.hypot(...data.qvel.slice(rackV, rackV + 6));
      const upright = data.xmat[bodies.printed_shelf * 9 + 8] > .96;
      if (Math.hypot(p[0] - rack.target[0], p[1] - rack.target[1]) > .05 || Math.abs(p[2] - rack.target[2]) > .025 || v > .04 || !upright || contacts(rack.name).supportForce<.05) return fail('置物架安装失败：位置、姿态或稳定性未通过');
      shelfAvailable = true; printerPhase = '已取件并安装';
      checks.push({ object: rack.name, destination: p, stable: true, upright });
    }
    if (stage.check === 'grip' && !contacts().touching.every(Boolean)) return fail(`抓取失败：${active}缺少双侧接触`);
    if(['grip','lift'].includes(stage.check) && active) rememberPayloadFrame(active);
    if (stage.check === 'grip' && config.items.find(i=>i.name===active)?.room) checks.push({object:active,grip:true,forces:contacts().gripForces});
    if (stage.check === 'lift') {
      if (itemLift < .05 || itemHold < 1) return fail('抓取失败：未实际抬升并保持');
      checks.push({ object: active, lift: itemLift, hold: itemHold });
    }
    if (stage.check === 'place') {
      const item = stage.item, p = bodyPosition(item.name);
      const distance = Math.hypot(p[0] - item.target[0], p[1] - item.target[1]);
      const stable = Math.hypot(...Array.from(data.qvel.slice(model.body_dofadr[bodies[item.name]], model.body_dofadr[bodies[item.name]] + 3))) < .04;
      // 篮区判据读 layout.basket（构建脚本单点维护），篮子挪位窗口自动跟随。
      const bk = config.layout.basket;
      const valid = item.area !== 'sofa' ? distance < .08 && Math.abs(p[2] - item.target[2]) < .035 : Math.abs(p[0] - bk.x) < bk.hx && Math.abs(p[1] - bk.y) < bk.hy && p[2] > bk.floor - .01 && p[2] < bk.floor + .20;
      const support=contacts(item.name), upright=data.xmat[bodies[item.name]*9+8]>.96;
      if (!valid || !stable || (item.room && (!upright || support.supportForce<.05))) return fail(`整理未通过：${item.label}未稳定放入收纳区`);
      completed.push(item.name);
      checks.push({ object: item.name, destination: p, stable, ...(item.room ? {upright,supportForce:support.supportForce}: {}) });
    }
    if (running) next();
  }

  const robotRoot = id('BODY', 'base_link');
  const robotBodies = new Set();
  for (let b=1;b<model.nbody;b++) { let a=b; while(a>0 && a!==robotRoot) a=model.body_parentid[a]; if(a===robotRoot) robotBodies.add(b); }
  const objectMembers=new Map();for(const root of Object.values(bodies)){const set=new Set();for(let b=1;b<model.nbody;b++){let a=b;while(a>0&&a!==root)a=model.body_parentid[a];if(a===root)set.add(b);}objectMembers.set(root,set);}
  const gripperBodies=new Set();const hands=[id('BODY','right_gripper_link'),id('BODY','left_gripper_link')];for(let b=1;b<model.nbody;b++)for(const hand of hands){let a=b;while(a>0 && a!==hand)a=model.body_parentid[a];if(a===hand)gripperBodies.add(b);}
  const armNames = Object.keys(config.home).filter(n=>n.startsWith('torso_') || n.startsWith('right_arm_'));
  let sensorProvider = null, objectObservations = {}, objectRotations = {}, pickRotation = null;
  let lastCollision = null, mapSignature = '', sensorSamples = 0;
  let route = [], replans = 0, observed = [], trackingError = 0, lastSense = -1, settled = 0;
  let nominalBase = config.startBase.slice(), cartStart = null, cartRotation = null, carryOffset = null, cartIntegral = [0,0,0], baseIntegral = [0,0], yawIntegral = 0, pickPosition = null;
  const readBase = () => ['base_slide_x','base_slide_y','base_hinge_z'].map(n=>data.qpos[joints[n].q]);
  function sense() {
    sensorSamples++;
    if(sensorProvider) {
      const snapshot=sensorProvider({time:data.time,base:readBase()});
      if(!snapshot || !Number.isFinite(snapshot.time) || Math.abs(data.time-snapshot.time)>.5 || !Array.isArray(snapshot.obstacles) || !snapshot.objects) throw Error('传感器观测缺失或过期');
      for(const o of snapshot.obstacles) if(![o.x,o.y,o.hx,o.hy].every(Number.isFinite) || o.hx<0 || o.hy<0) throw Error('障碍观测无效');
      observed=snapshot.obstacles; objectObservations=snapshot.objects;objectRotations=snapshot.rotations ?? {};
      lastSense=data.time; return;
    }
    objectObservations=Object.fromEntries(Object.keys(bodies).map(n=>[n,bodyPosition(n)]));
    objectRotations=Object.fromEntries(Object.keys(bodies).map(n=>[n,Array.from(data.xmat.slice(bodies[n]*9,bodies[n]*9+9))]));
    const excluded = new Set(active && sequence[index]?.carrying ? objectMembers.get(bodies[active]) : []);
    observed = observeObstacles(model,data,robotBodies,excluded,['tour','home','navigate'].includes(mode) ? 1.35 : sequence[index]?.carrying ? 1.6 : .64);
    lastSense=data.time;
  }
  function observedPosition(name) {
    const p=objectObservations[name];
    if(!Array.isArray(p) || p.length!==3 || !p.every(Number.isFinite)) throw Error('缺少目标物观测：'+name);
    return p;
  }
  function collisionOnRoute(candidate, stage) {
    scratch.qpos.set(data.qpos); scratch.qvel.fill(0);
    const origin=readBase(), payload=stage.carrying && active ? bodies[active] : -1;
    const payloadQ=payload>0 ? model.jnt_qposadr[model.body_jntadr[payload]] : -1;
    for(let i=1;i<candidate.length;i++) {
      const a=candidate[i-1], b=candidate[i], steps=Math.ceil(Math.hypot(b[0]-a[0],b[1]-a[1])/.08);
      for(let j=1;j<=steps;j++) {
        const p=a.map((v,k)=>v+(b[k]-v)*j/steps);
        scratch.qpos[joints.base_slide_x.q]=p[0];scratch.qpos[joints.base_slide_y.q]=p[1];
        if(payloadQ>=0){
          scratch.qpos[payloadQ]=data.qpos[payloadQ]+p[0]-origin[0];scratch.qpos[payloadQ+1]=data.qpos[payloadQ+1]+p[1]-origin[1];
        }
        forwardScratch();
        let hit=false;const vector=scratch.contact;
        try {for(let k=0;k<scratch.ncon;k++){const c=vector.get(k);try{
          const b1=model.geom_bodyid[c.geom1], b2=model.geom_bodyid[c.geom2];
          const carrying=stage.carrying && active ? bodies[active] : -1;
          const members=objectMembers.get(carrying);const own1=robotBodies.has(b1)||members?.has(b1), own2=robotBodies.has(b2)||members?.has(b2);
          if(c.dist<-.001 && own1!==own2 && c.geom1!==floor && c.geom2!==floor) { hit=true;lastCollision=[c.geom1,c.geom2].map(g=>mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM.value,g)||mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY.value,model.geom_bodyid[g]));}
        } finally {c.delete();}}} finally {vector.delete();}
        if(hit)return {x:p[0],y:p[1],hx:.08,hy:.08};
      }
    }
    return null;
  }
  function armPenetration(stage) {
    let depth=0; const vector=scratch.contact;
    try {for(let i=0;i<scratch.ncon;i++){const c=vector.get(i);try {
      const b1=model.geom_bodyid[c.geom1], b2=model.geom_bodyid[c.geom2];
      if(robotBodies.has(b1)===robotBodies.has(b2) || c.geom1===floor || c.geom2===floor)continue;
      const target=active ? bodies[active] : -1;
      if((objectMembers.get(target)?.has(b1) || objectMembers.get(target)?.has(b2)) && (stage.carrying || gripperBodies.has(b1) || gripperBodies.has(b2)))continue;
      if(-c.dist>depth){depth=-c.dist;if(depth>.003){lastCollision=[c.geom1,c.geom2].map(g=>mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM.value,g)||mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY.value,model.geom_bodyid[g]));}}
    }finally {c.delete();}}}finally {vector.delete();}
    return depth;
  }
  function solveLinear(a,b) {
    const n=b.length, m=a.map((r,i)=>[...r,b[i]]);
    for(let i=0;i<n;i++) { let k=i;for(let j=i+1;j<n;j++)if(Math.abs(m[j][i])>Math.abs(m[k][i]))k=j;
      [m[i],m[k]]=[m[k],m[i]]; const d=m[i][i];if(Math.abs(d)<1e-12)return b.map(()=>0);
      for(let j=i;j<=n;j++)m[i][j]/=d;
      for(let k=0;k<n;k++)if(k!==i){const f=m[k][i];for(let j=i;j<=n;j++)m[k][j]-=f*m[i][j];}
    } return m.map(r=>r[n]);
  }
  function trackArm(stage, blend) {
    const solvingNames = armNames;
    // Solve torso and right arm together from current object observations.
    scratch.qpos.set(data.qpos);
    for(const n of solvingNames) scratch.qpos[joints[n].q] = from[n]+((stage.target[n]??from[n])-from[n])*blend;
    for(const [i,n] of ['base_slide_x','base_slide_y','base_hinge_z'].entries()) scratch.qpos[joints[n].q]=readBase()[i];
    forwardScratch();
    let desired=Array.from(scratch.site_xpos.slice(handSite*3,handSite*3+3));
    let rotation=Array.from(scratch.site_xmat.slice(handSite*9,handSite*9+9));
    if(stage.cartesian) {
      const c=stage.cartesian, item=c.item;
      const point=c.destination ? item.target : stage.fixedPick ? pickPosition : observedPosition(item.name);
      const offset=item.graspOffset ?? [0,0,0];
      const b=readBase(),forward=[Math.cos(b[2]),Math.sin(b[2])];
      const reach=forward.reduce((v,f,k)=>v+f*(cartStart[k]-b[k]),0),advance=Math.max(0,.15-reach);
      const naturalRaise=c.raise && (item.approachHeight!==undefined || item.room);
      const raised=naturalRaise ? [cartStart[0]+forward[0]*advance,cartStart[1]+forward[1]*advance,Math.max(cartStart[2]+.08,point[2]+item.graspHeight+.18)] : [cartStart[0],cartStart[1],Math.max(cartStart[2]+.2,1.2,point[2]+item.graspHeight+.5)];
      const final=c.raise ? raised : point.map((v,k)=>v+offset[k]+(k===2?item.graspHeight+c.height:0));
      if(c.destination && item.area==='sofa') final[2]=item.target[2]+item.graspHeight+(item.releaseClearance??.04)+c.height;
      desired=final.map((v,k)=>cartStart[k]+(v-cartStart[k])*blend);
      if(!c.destination && !c.raise && !c.height) pickPosition=Array.from(point);
      const yaw=item.yaw??0, a=Math.cos(yaw), sine=Math.sin(yaw); rotation=item.rotation ?? (!c.destination ? (stage.fixedPick ? pickRotation : objectRotations[item.name]) : null) ?? [a,-sine,0,sine,a,0,0,0,1];
      if(c.raise && !naturalRaise) rotation=cartRotation;
      if(rotation.length!==9 || !rotation.every(Number.isFinite)) throw Error('目标物姿态观测无效');
      if(!c.raise && !c.destination && !item.rotation) {const local=[offset[0],offset[1],offset[2]+item.graspHeight];const goal=point.map((v,k)=>v+rotation[k*3]*local[0]+rotation[k*3+1]*local[1]+rotation[k*3+2]*local[2]+(k===2?c.height:0));desired=goal.map((v,k)=>cartStart[k]+(v-cartStart[k])*blend);}
      if(c.height && !c.raise && !c.destination && !stage.carrying && item.approachOffset) {
        const goal=point.map((v,k)=>v+offset[k]+(k===2?item.graspHeight:0)+item.approachOffset[k]);
        desired=goal.map((v,k)=>cartStart[k]+(v-cartStart[k])*blend);
      }
    }
    if(stage.cartesian?.destination && (stage.carrying || /放到|放回|轻放|放入/.test(stage.label))) {
      const c=stage.cartesian, object=observedPosition(c.item.name), r=objectRotations[c.item.name] ?? rotation;
      const worldHand=Array.from(data.site_xmat.slice(handSite*9,handSite*9+9));
      const transpose=[r[0],r[3],r[6],r[1],r[4],r[7],r[2],r[5],r[8]];
      const multiply=(a,b)=>Array.from({length:9},(_,i)=>[0,1,2].reduce((v,k)=>v+a[Math.floor(i/3)*3+k]*b[k*3+i%3],0));
      const frame=payloadFrames[c.item.name] ?? null;
      // Freeze the measured grasp transform after lifting. Recomputing it on every
      // tick made the hand chase its own motion whenever the object touched a surface.
      const yaw=c.item.yaw??0,cos=Math.cos(yaw),sin=Math.sin(yaw);
      const objectGoal=[cos,-sin,0,sin,cos,0,0,0,1];
      const correction=frame ? objectGoal : multiply(rotation,transpose);
      const delta=frame?.position ?? cartStart.map((_,k)=>data.site_xpos[handSite*3+k]-object[k]);
      const final=c.item.target.map((v,k)=>v+(k===2?c.height+(c.item.area==='sofa'?(c.item.releaseClearance??.04):c.item.name===rack.name?0:.012):0)+[0,1,2].reduce((v,j)=>v+correction[k*3+j]*delta[j],0));
      desired=final.map((v,k)=>cartStart[k]+(v-cartStart[k])*blend);
      rotation=multiply(correction,frame?.rotation ?? worldHand);
    }
    if(stage.navigation && stage.carrying) { const b=readBase();desired=carryOffset.map((v,k)=>v+(k<2?b[k]:0));rotation=cartRotation; }
    if(stage.cartesian && ['shelf','place'].includes(stage.check)) { desired=cartStart.map((v,k)=>v+(k===2?stage.cartesian.height*blend:0));rotation=cartRotation; }
    if(stage.retract) {
      const yaw=readBase()[2],away=[-Math.cos(yaw),-Math.sin(yaw),0];
      const lift=.02*blend;
      desired=cartStart.map((v,k)=>v+(k===2?lift:away[k]*(stage.retractDistance??.24)*blend));rotation=cartRotation;
    }
    // 对准中段沿抬升弧线横移：关节空间大幅换姿时手臂物理滞后会下坠，鼓包使其保持高位不扫过物品。
    if(stage.arc && !stage.carrying) desired[2]+=Math.sin(Math.PI*Math.min(1,blend))*stage.arc;
    if(stage.cartesian) rotation=blendRotation(cartRotation,rotation,blend);
    const actualError=desired.map((v,k)=>v-data.site_xpos[handSite*3+k]);
    if(stage.carrying || stage.retract || ['place','shelf'].includes(stage.check)) { for(let k=0;k<3;k++){cartIntegral[k]=Math.max(-.05,Math.min(.05,cartIntegral[k]+actualError[k]*.12));desired[k]+=cartIntegral[k];} }
    if(!stage.cartesian && stage.followObject && active) {
      const item=[...config.items,rack].find(x=>x.name===active);
      const origin=item?.pos;
      const current=observedPosition(active);
      for(let k=0;k<3;k++)desired[k]+=current[k]-origin[k];
    }
    scratch.qpos.set(data.qpos);
    let postureReference=null;
    if(stage.cartesian && !stage.retract) {
      const c=stage.cartesian, p=config.plans[c.item.name];
      const seed=c.destination ? (c.height ? (p.placeAbove??p.above) : (p.place??p.grasp)) : (c.raise || c.height ? p.above : p.grasp);
      if(!(c.item.room && c.destination) && (c.item.approachHeight!==undefined || c.item.room)) {
        // Warm-start from measured joints. A weak posture objective selects a natural
        // solution without sweeping through the furniture along joint interpolation.
        postureReference=solvingNames.map(n=>from[n]+(seed[n]-from[n])*blend);
      } else if(!c.raise) {
        for(const n of solvingNames) scratch.qpos[joints[n].q]=from[n]+(seed[n]-from[n])*blend;
      }
    }
    const residual=()=>[...desired.map((v,k)=>v-scratch.site_xpos[handSite*3+k]),...rotation.map((v,k)=>(v-scratch.site_xmat[handSite*9+k])*.18), -20*armPenetration(stage), ...(postureReference ? solvingNames.map((n,k)=>(postureReference[k]-scratch.qpos[joints[n].q])*.006) : [])];
    for(let iter=0;iter<18;iter++) {
      forwardScratch();const e=residual();
      if(Math.hypot(...e)<.002)break;
      const columns=solvingNames.map(n=>{const q=joints[n].q,old=scratch.qpos[q];scratch.qpos[q]=old+.0001;forwardScratch();const r=residual();scratch.qpos[q]=old;return e.map((v,k)=>(v-r[k])/.0001);});
      const a=columns.map((c,i)=>columns.map((d,j)=>c.reduce((v,x,k)=>v+x*d[k],0)+(i===j?.003:0)));
      const dq=solveLinear(a,columns.map(c=>c.reduce((v,x,k)=>v+x*e[k],0)));
      solvingNames.forEach((n,i)=>{const j=id('JOINT',n),q=joints[n].q;scratch.qpos[q]=Math.max(model.jnt_range[j*2]+.0001,Math.min(model.jnt_range[j*2+1]-.0001,scratch.qpos[q]+Math.max(-.06,Math.min(.06,dq[i]))));});
    }
    forwardScratch();
    if(armPenetration(stage)>.003) throw Error('机械臂规划停止：目标轨迹与周围物体碰撞');
    trackingError=Math.hypot(...actualError);
    for(const n of solvingNames) targets[n]+=Math.max(-.06,Math.min(.06,scratch.qpos[joints[n].q]-targets[n]));
  }
  let sample = 0;
  function step() {
    const stage = running ? sequence[index] : null;
    if (stage) {
      elapsed += model.opt.timestep;
      const t = Math.min(1, elapsed / stage.duration), s = t * t * t * (10 - 15 * t + 6 * t * t);
      for (const [name, value] of Object.entries(stage.target)) if(!stage.cartesian || !armNames.includes(name)) targets[name] = from[name] + (value - from[name]) * s;
      if(data.time-lastSense >= .10 || lastSense<0) {
        try { sense(); } catch(e) { return fail(e.message); }
        if(stage.navigation) {
          const current=readBase();
          if(stage.goalObject) { try {const p=observedPosition(stage.goalObject.name);stage.navigation=stage.goalObject.base.map((v,k)=>v+(k<2?p[k]-stage.goalObject.pos[k]:0));nominalBase=stage.navigation.slice();} catch(e) {return fail(e.message);} }
          while(route?.length>2 && Math.hypot(route[1][0]-current[0],route[1][1]-current[1])<.04)route.splice(1,1);
          const signature=JSON.stringify([stage.navigation.map(v=>Math.round(v*100)),observed.map(o=>[o.id,...[o.x,o.y,o.hx,o.hy].map(v=>Math.round(v*100))])]);
          if(route?.length && mapSignature===signature && !collisionOnRoute([current.slice(0,2),route[1]],stage)) route[0]=current.slice(0,2);
          else {
          const blocked=[...observed]; route=null;
          const marginOverlap=observed.some(o=>Math.hypot(Math.max(0,Math.abs(current[0]-o.x)-o.hx),Math.max(0,Math.abs(current[1]-o.y)-o.hy))<.28);
          const radius=['tour','home','navigate'].includes(mode) ? .48 : marginOverlap && !collisionOnRoute([current.slice(0,2),[current[0]+.001,current[1]]],stage) ? .26 : .28;
          for(let attempt=0;attempt<12;attempt++){const candidate=planPath(current.slice(0,2),stage.navigation.slice(0,2),blocked,radius,.08,config.layout.bounds);if(!candidate)break;const collision=collisionOnRoute(candidate,stage);if(!collision){route=candidate;break;}blocked.push(collision);}
          replans++;
          if(!route) { const nearby=observed.filter(o=>[current,stage.navigation].some(p=>Math.hypot(Math.max(0,Math.abs(p[0]-o.x)-o.hx),Math.max(0,Math.abs(p[1]-o.y)-o.hy))<.30)).map(o=>Number.isInteger(o.id) && o.id>=0 && o.id<model.ngeom ? (mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM.value,o.id)||'模型障碍') : '外部障碍'); return fail('实时规划停止：目标或通道被障碍占据 '+(nearby.join('、') || lastCollision?.join(' / ') || '路径无法通过')); }
          }
          if(route && !stage.timeout){const length=route.slice(1).reduce((d,p,i)=>d+Math.hypot(p[0]-route[i][0],p[1]-route[i][1]),0);stage.timeout=Math.min(180,Math.max(stage.duration+30,length/(stage.carrying?.15:.22)*1.8+10));}
          mapSignature=signature;
        }
        if(stage.cartesian || stage.navigation && stage.carrying) { try {
          const control=stage;
          if(control.cartesian?.destination && !control.cartesian.height && control.carrying && (control.cartesian.item.name===rack.name ? rackAtTable() : control.cartesian.item.area==='desk' && itemAtSurface(control.cartesian.item))) {
            // Once the decks touch the table, hold the measured arm pose instead of pressing the torso into the furniture.
            for(const n of armNames)targets[n]=data.qpos[joints[n].q];
          } else trackArm(control,s); } catch(e) { return fail(e.message); } }
        
        if(stage.carrying && active) {
          const forces=contacts().gripForces, desiredForce=active===rack.name ? 45 : 15;
          // The rack is pinched vertically: regulate average closing force so the
          // fingers keep a fixed centre instead of following its weight downward.
          const average=(forces[0]+forces[1])/2;
          for(let k=0;k<2;k++) {const n='right_gripper_finger_joint'+(k+1), measured=active===rack.name?average:forces[k];targets[n]=Math.max(.001,Math.min(.05,targets[n]+Math.max(-.0005,Math.min(.0005,(measured-desiredForce)*.00008))));}
        }
      }
      if(stage.navigation && route?.length) {
        const current=readBase(), waypoint=route[1] ?? stage.navigation;
        const d=Math.hypot(waypoint[0]-current[0],waypoint[1]-current[1]);
        const speed=stage.carrying?.15:.22;
        for(const [k,n] of ['base_slide_x','base_slide_y'].entries()) {
          const e=waypoint[k]-current[k];baseIntegral[k]=Math.max(-.12,Math.min(.12,baseIntegral[k]+(e/Math.max(d,.001)*Math.min(speed,d*2)-data.qvel[joints[n].v])*model.opt.timestep*.4));
          targets[n]=current[k]+e*Math.min(1,speed*.15/Math.max(d,.001))+baseIntegral[k];
        }
        const yawError=Math.atan2(Math.sin(stage.navigation[2]-current[2]),Math.cos(stage.navigation[2]-current[2]));
        yawIntegral=Math.max(-.4,Math.min(.4,yawIntegral+(Math.max(-.4,Math.min(.4,yawError*2))-data.qvel[joints.base_hinge_z.v])*model.opt.timestep*.4));
        targets.base_hinge_z=current[2]+Math.max(-.06,Math.min(.06,yawError))+yawIntegral;
      }
    }
    for (const [name, value] of Object.entries(targets)) {
      const a = act[name], v = joints[name].v, kp = model.actuator_gainprm[a * 10];
      const ff = (data.qfrc_bias[v] - data.qfrc_gravcomp[v]) / kp;
      data.ctrl[a] = Math.max(model.actuator_ctrlrange[a * 2], Math.min(model.actuator_ctrlrange[a * 2 + 1], value + ff));
    }
    if (!rackReleased) holdFabrication();
    mj.mj_step(model, data);
    if (!rackReleased) holdFabrication();
    if (stage?.printing) printProgress = Math.min(1, elapsed / stage.duration);
    if (sample++ % 25 === 0 && !Array.from(data.qpos).every(Number.isFinite)) return fail('物理状态异常');
    if (!running) return;
    if (stage.carrying && active) {
      const p = bodyPosition(active), dz = p[2] - initials[active][2];
      itemLift = Math.max(itemLift, dz); lifted = Math.max(lifted, dz);
      if (dz > .05) { itemHold += model.opt.timestep; hold = Math.max(hold, itemHold); } else itemHold = 0;
      if (elapsed > 1 && stage.label.includes('搬向') && dz < .05) return fail('搬运失败：物品滑落');
    }
    const baseError=stage.navigation ? Math.hypot(...readBase().slice(0,2).map((v,k)=>v-stage.navigation[k])) : 0;
    const armStage=!!stage.cartesian;
    const contactReady=stage.check==='grip' ? contacts().touching.every(Boolean) : true;
    const placingRack=stage.cartesian?.destination && stage.cartesian.item.name===rack.name && !stage.cartesian.height && stage.carrying;
    const rackPosition=placingRack?bodyPosition(rack.name):null;
    const rackReady=placingRack && Math.hypot(rackPosition[0]-rack.target[0],rackPosition[1]-rack.target[1])<.05 && Math.abs(rackPosition[2]-rack.target[2])<.025 && Math.hypot(...data.qvel.slice(rackV,rackV+6))<.04 && data.xmat[bodies.printed_shelf*9+8]>.96 && contacts(rack.name).supportContact;
    const deskReady=stage.cartesian?.destination && !stage.cartesian.height && stage.carrying && stage.cartesian.item.area==='desk' && itemAtSurface(stage.cartesian.item);
    const arrived=placingRack ? rackReady : deskReady || contactReady && (stage.navigation ? Math.abs(Math.atan2(Math.sin(readBase()[2]-stage.navigation[2]),Math.cos(readBase()[2]-stage.navigation[2])))<.04 && baseError<.025 && Math.hypot(data.qvel[joints.base_slide_x.v],data.qvel[joints.base_slide_y.v])<.04 : !armStage || trackingError<(stage.cartesian && !stage.cartesian.height && !stage.cartesian.raise ? .02 : .008));
    settled=arrived ? settled+model.opt.timestep : 0;
    if(elapsed>=stage.duration && settled>=(stage.navigation || stage.cartesian || stage.check==='grip' ? .2 : 0)) checkStage(stage);
    else if(elapsed>(stage.timeout ?? Math.max(stage.duration*5,stage.duration+30))) fail(stage.check==='grip' ? `抓取失败：${active}缺少双侧接触` : '闭环执行超时：未到达目标或无法保持接触');
  }

  reset();
  return {
    mj, model, data, config, bodies, joints, act, start, reset, navigateTo, step, contacts, bodyPosition, history,
    navigationMap() {
      const excluded=new Set(active && sequence[index]?.carrying ? objectMembers.get(bodies[active]) : []);
      return {radius:['tour','home','navigate'].includes(mode)?.48:.28,base:readBase(),goal:running?(sequence[index]?.navigation ?? (mode==='navigate'?sequence.find(s=>s.navigation)?.navigation:null)):null,route:running?(route??[]):[],
        obstacles:running || sensorProvider ? observed : observeObstacles(model,data,robotBodies,excluded,['tour','home','navigate'].includes(mode) ? 1.35 : sequence[index]?.carrying ? 1.6 : .64)};
    },
    setSensorProvider(provider) { if(provider!==null && typeof provider!=='function') throw Error('传感器接口需要函数');sensorProvider=provider;lastSense=-1; },
    get running(){return running;},
    get status(){return status;},
    get state() {
      return { mode, running, status, error, index, active, progress: index < 0 ? 0 : Math.min(1, (index + (running ? elapsed / sequence[index].duration : 0)) / sequence.length),
        visitedRooms:[...visitedRooms], currentRoom:config.layout.rooms.find(r=>{const p=readBase(),b=r.bounds;return p[0]>b[0]&&p[0]<b[1]&&p[1]>b[2]&&p[1]<b[3];})?.name ?? '走廊',
        lifted, hold, organized: completed.length,
        completed: [...completed], checks: [...checks],
        printer: { phase: printerPhase, progress: printProgress, shelfAvailable, rackReleased },
        planning: { sensor: sensorProvider ? 'external observations + encoders + contact' : 'ideal simulated geometry and object pose + encoders + contact', replans, sensorSamples, route, obstacles: observed.length, obstacleMap: observed, base: readBase(), goal:sequence[index]?.navigation, lastCollision, trackingError } };
    },
    dispose() { scratch.delete(); forceBuffer.delete(); data.delete(); model.delete(); },
  };
}
