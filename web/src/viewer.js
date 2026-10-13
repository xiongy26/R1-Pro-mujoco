import * as THREE from 'three';
import {createLargePrinter} from './printer.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// 参数化圆角保留物理尺寸；渲染位姿始终来自 MuJoCo。
function roundedBox(width, depth, height, radius = .035) {
  const geometry = new THREE.BoxGeometry(width, depth, height, 10, 10, 8);
  const points = geometry.attributes.position;
  const r = Math.min(radius, width / 2, depth / 2, height / 2);
  const half = [width / 2 - r, depth / 2 - r, height / 2 - r];
  for (let i = 0; i < points.count; i++) {
    const p = [points.getX(i), points.getY(i), points.getZ(i)];
    const c = p.map((v, k) => THREE.MathUtils.clamp(v, -half[k], half[k]));
    const n = new THREE.Vector3(...p.map((v, k) => v - c[k])).normalize().multiplyScalar(r);
    points.setXYZ(i, c[0] + n.x, c[1] + n.y, c[2] + n.z);
  }
  geometry.computeVertexNormals();
  return geometry;
}

function canvasTexture(kind) {
  const cv = document.createElement('canvas'); cv.width = cv.height = 512;
  const c = cv.getContext('2d');
  let seed = 171;
  const random = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  if (kind === 'wood') {
    c.fillStyle = '#c4a27a'; c.fillRect(0, 0, 512, 512);
    for (let y = 0; y < 512; y += 48) {
      c.fillStyle = `rgba(${115 + random() * 45},88,50,.10)`; c.fillRect(0, y, 512, 47);
      c.strokeStyle = 'rgba(61,43,24,.20)'; c.strokeRect(0, y, 512, 48);
      for (let j = 0; j < 12; j++) {
        c.strokeStyle = `rgba(87,55,24,${.025 + random() * .045})`;
        c.beginPath(); c.moveTo(0, y + j * 4);
        c.bezierCurveTo(130, y + j * 4 + 3, 280, y + j * 4 - 3, 512, y + j * 4); c.stroke();
      }
      for (let x = (y % 96 ? 84 : 0); x < 512; x += 168) {
        c.beginPath(); c.moveTo(x, y); c.lineTo(x, y + 48); c.stroke();
      }
    }
  } else {
    c.fillStyle = kind === 'wicker' ? '#c7ad80' : '#deded6'; c.fillRect(0, 0, 512, 512);
    const step = kind === 'wicker' ? 12 : 3;
    for (let i = 0; i < 512; i += step) {
      c.strokeStyle = `rgba(65,60,45,${kind === 'wicker' ? .3 : .08})`; c.lineWidth = kind === 'wicker' ? 3 : 1;
      c.beginPath(); c.moveTo(i, 0); c.lineTo(i, 512); c.stroke();
      c.strokeStyle = 'rgba(255,255,240,.20)'; c.beginPath(); c.moveTo(0, i); c.lineTo(512, i); c.stroke();
    }
    for (let i = 0; i < 7000; i++) {
      c.fillStyle = random() > .5 ? 'rgba(255,255,255,.06)' : 'rgba(50,45,30,.05)';
      c.fillRect(random() * 512, random() * 512, 1, 1);
    }
  }
  const texture = new THREE.CanvasTexture(cv);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.colorSpace = THREE.SRGBColorSpace; texture.anisotropy = 8;
  texture.repeat.set(kind === 'wood' ? 7 : 3, kind === 'wood' ? 7 : 3);
  return texture;
}

export function createViewer(container, sim) {
  const scene = new THREE.Scene(); scene.background = new THREE.Color('#e7e8e0');
  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.75));
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.0;
  container.append(renderer.domElement);
  const camera = new THREE.PerspectiveCamera(44, 1, .03, 60); camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true; controls.minDistance = .15; controls.maxDistance = 60; controls.maxPolarAngle = Math.PI;
  scene.add(new THREE.HemisphereLight(0xfff5e6, 0x897e70, 1.7));
  const sun = new THREE.DirectionalLight(0xffeed6, 3.1); sun.position.set(-3.3, -4, 7);
  sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -14, right: 14, top: 14, bottom: -14, near: .1, far: 35 });
  sun.shadow.bias = -.0002; scene.add(sun);
  const fill = new THREE.DirectionalLight(0xeaf2ff, .8); fill.position.set(3, 2, 4); scene.add(fill);
  const m = sim.model, meshes = [], matrix = new THREE.Matrix4();
  const wood = canvasTexture('wood'), fabric = canvasTexture('fabric'), wicker = canvasTexture('wicker');
  const timber = wood.clone(); timber.repeat.set(1.5, 1.5); timber.needsUpdate = true;
  const material = (color, roughness = .7, map = null) => new THREE.MeshStandardMaterial({ color, roughness, map });
  const sphere = (radius) => new THREE.SphereGeometry(radius, 24, 16);
  function meshGeometry(id) {
    const va = m.mesh_vertadr[id], vn = m.mesh_vertnum[id], fa = m.mesh_faceadr[id], fn = m.mesh_facenum[id];
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(m.mesh_vert.slice(va * 3, (va + vn) * 3)), 3));
    g.setIndex(new THREE.BufferAttribute(new Uint32Array(m.mesh_face.slice(fa * 3, (fa + fn) * 3)), 1));
    g.computeVertexNormals(); return g;
  }
  function deco(g, color, pos, parent = scene, map = null) {
    const o = new THREE.Mesh(g, material(color, .8, map)); o.position.set(...pos);
    o.castShadow = true; o.receiveShadow = true; parent.add(o); return o;
  }
  function cylinder(radius, length) {
    const g = new THREE.CylinderGeometry(radius, radius, length, 24); g.rotateX(Math.PI / 2); return g;
  }
  const details = new Map();
  for (let i = 0; i < m.ngeom; i++) {
    if (m.geom_group[i] === 3 || m.geom_rgba[i * 4 + 3] === 0) continue;
    const name = mjName('GEOM', i);
    if (name.startsWith('printer_')) continue;
    const s = m.geom_size.slice(i * 3, i * 3 + 3), t = m.geom_type[i];
    let g;
    if (t === 0) g = new THREE.PlaneGeometry(16.7, 14.8);
    else if (t === 2) g = sphere(s[0]);
    else if (t === 3) { g = new THREE.CapsuleGeometry(s[0], 2 * s[1], 5, 16); g.rotateX(Math.PI / 2); }
    else if (t === 4) { g = sphere(1); g.scale(...s); }
    else if (t === 5) g = cylinder(s[0], 2 * s[1]);
    else if (t === 6) g = roundedBox(2 * s[0], 2 * s[1], 2 * s[2], name.startsWith('sofa_') ? .07 : .012);
    else if (t === 7) g = meshGeometry(m.geom_dataid[i]); else continue;
    const mid = m.geom_matid[i], rgba = mid >= 0 ? m.mat_rgba.slice(mid * 4, mid * 4 + 4) : m.geom_rgba.slice(i * 4, i * 4 + 4);
    const map = t === 0 ? wood : name.startsWith('sofa_') || name === 'rug' ? fabric : name.startsWith('basket_') ? wicker : /table|cabinet|coffee/.test(name) ? timber : null;
    const mat = material(new THREE.Color(...rgba.slice(0, 3)), t === 7 ? .48 : .8, map);
    if (t === 7) mat.metalness = .13;
    if (rgba[3] < 1) { mat.transparent = true; mat.opacity = rgba[3]; mat.depthWrite = false; }
    const mesh = new THREE.Mesh(g, mat); mesh.castShadow = t !== 0; mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false; scene.add(mesh); meshes[i] = mesh; details.set(name, mesh);
  }
  function mjName(type, id) { return sim.mj.mj_id2name(m, sim.mj.mjtObj['mjOBJ_' + type].value, id) || ''; }

  // 几何细节跟随同一个物理物体，不另行设置运动坐标。
  const cup = details.get('desk_cup_geom');
  deco(new THREE.TorusGeometry(.025, .003, 8, 28), 0xe1e4dc, [0, 0, .044], cup);
  const cupInside = deco(cylinder(.022, .004), 0x463323, [0, 0, .042], cup); cupInside.castShadow = false;
  const handle = deco(new THREE.TorusGeometry(.024, .0045, 8, 28), 0x758e94, [.035, 0, 0], cup);
  handle.rotation.x = Math.PI / 2; handle.scale.x = .75;
  const bottle = details.get('desk_bottle_geom');
  deco(cylinder(.014, .024), 0x618478, [0, 0, .081], bottle);
  deco(cylinder(.015, .010), 0xdfdfd2, [0, 0, .097], bottle);
  const label = deco(cylinder(.0264, .047), 0xd8d7be, [0, 0, -.009], bottle);
  label.material.roughness = .95;
  const block = details.get('desk_toy_geom');
  for (const x of [-.014, .014]) for (const y of [-.012, .012]) deco(cylinder(.007, .008), 0xd39551, [x, y, .038], block);
  const plush = details.get('sofa_plush_geom');
  plush.geometry = sphere(.040); plush.geometry.scale(1, 1, 1.62);
  // 子部件形状按自身尺寸，不继承额外拉伸。
  const headToy = deco(sphere(.033), 0xb89973, [0, 0, .058], plush, fabric);
  for (const x of [-.025, .025]) deco(sphere(.014), 0xa68a65, [x, 0, .080], plush, fabric);
  for (const x of [-.009, .009]) deco(sphere(.0028), 0x252822, [x, -.031, .060], plush);
  deco(sphere(.005), 0xead5ae, [0, -.032, .051], plush);
  const remote = details.get('sofa_remote_geom');
  for (let x = -.052; x <= .053; x += .020) for (let y of [-.012, 0, .012]) deco(cylinder(.0035, .003), x < -.03 ? 0xbc5543 : 0x8e9793, [x, y, .013], remote);
  const book = details.get('sofa_book_geom');
  deco(roundedBox(.151, .061, .033, .003), 0xe5dfc9, [0, 0, 0], book);
  deco(new THREE.BoxGeometry(.006, .065, .001), 0xe8b48c, [-.055, 0, .0205], book);
  const shaft = details.get('broom_shaft');
  const toolHandle = details.get('broom_handle');
  for (let z = -.04; z <= .04; z += .008) deco(new THREE.TorusGeometry(.0242, .0012, 5, 24), 0x405147, [0, 0, z], toolHandle);
  for (let z of [.48, .50, .52]) deco(cylinder(.013, .014), 0xa5b1a1, [0, 0, z], shaft);
  const brush = details.get('broom_head');
  brush.geometry = roundedBox(.24, .04, .022, .008); brush.geometry.translate(0, 0, .014);
  const fibers = new THREE.InstancedMesh(cylinder(.0015, .032), material(0x596c48), 208);
  fibers.castShadow = false;
  const fiberMatrix = new THREE.Matrix4();
  let fiberCount = 0;
  for (let x = -.11; x < .111; x += .007) for (const y of [-.014, -.005, .005, .014]) {
    fiberMatrix.makeTranslation(x, y, -.008); fibers.setMatrixAt(fiberCount++, fiberMatrix);
  }
  fibers.count = fiberCount; brush.add(fibers);


  for (const x of [-2.54, -1.97]) {
    const pillow = deco(roundedBox(.37, .13, .36, .07), x < -2.4 ? 0xc6b591 : 0x7e978c, [x, 2.20, .70], scene, fabric);
    pillow.rotation.x = -.25; pillow.rotation.y = x < -2.4 ? -.13 : .09;
  }
  const blanket = new THREE.PlaneGeometry(.43, .90, 20, 32), bp = blanket.attributes.position;
  for (let i = 0; i < bp.count; i++) {
    const y = bp.getY(i), drop = Math.max(0, -y - .08);
    bp.setXYZ(i, bp.getX(i), y, -.15 * Math.sin(y * 3) - drop * .85 + .012 * Math.sin(bp.getX(i) * 95));
  }
  blanket.computeVertexNormals();
  const throwBlanket = deco(blanket, 0xc6ab8e, [-.50, 1.98, .82], scene, fabric); throwBlanket.material.side = THREE.DoubleSide;
  for (const y of [-.95, 2.10]) deco(roundedBox(.016, .09, .085, .005), 0xece8dd, [-2.966, y, .34]);
  for (let i = 0; i < 3; i++) {
    const magazine = deco(roundedBox(.24, .17, .010, .003), [0xa78866, 0x698479, 0x8b7899][i], [-2.0, -.35, .420 + i * .012]);
    magazine.rotation.z = .06 * i;
  }
  const plantPot = deco(new THREE.CylinderGeometry(.17, .13, .25, 28), 0xb8a689, [-2.67, 2.48, .15]); plantPot.rotation.x = Math.PI / 2;
  for (let i = 0; i < 18; i++) {
    const angle = i * 2.4, z = .35 + (i % 5) * .095;
    const leaf = deco(sphere(1), i % 2 ? 0x527456 : 0x6a885f, [-2.67 + Math.cos(angle) * .16, 2.48 + Math.sin(angle) * .16, z]);
    leaf.scale.set(.042, .13, .10); leaf.rotation.z = angle;
  }
  for (let i = 0; i < 4; i++) deco(roundedBox(.16, .24, .027, .003), [0x789485, 0xb08d66, 0x687d86, 0xc5b496][i], [2.20, 2.4, .905 + i * .029]);
  // 落地灯真实锥形灯罩、纤细立杆，放在沙发旁。
  deco(cylinder(.17, .023), 0x575a50, [-.32, 2.54, .018]);
  deco(cylinder(.012, 1.36), 0x686959, [-.32, 2.54, .70]);
  const shade = deco(new THREE.CylinderGeometry(.17, .25, .28, 32, 1, true), 0xe4d7b8, [-.32, 2.54, 1.47]); shade.rotation.x = Math.PI / 2; shade.material.side = THREE.DoubleSide;
  const lamp = new THREE.PointLight(0xffdba8, 1.0, 3.0, 2); lamp.position.set(-.32, 2.54, 1.40); scene.add(lamp);

  const mapLabels=[];
  for(const room of sim.config.layout.rooms){
    const canvas=document.createElement('canvas');canvas.width=512;canvas.height=96;
    const ctx=canvas.getContext('2d');ctx.fillStyle='#f7f6eeeb';ctx.fillRect(0,0,512,96);
    ctx.font='bold 42px sans-serif';ctx.textAlign='center';ctx.fillStyle='#365648';ctx.fillText(room.name,256,62);
    const label=new THREE.Sprite(new THREE.SpriteMaterial({map:new THREE.CanvasTexture(canvas),depthTest:false,transparent:true}));
    const b=room.bounds;label.position.set((b[0]+b[1])/2,b[2]+.35,.12);label.scale.set(1.3,.245,1);scene.add(label);mapLabels.push(label);
  }
  {
    const canvas=document.createElement('canvas');canvas.width=512;canvas.height=96;
    const ctx=canvas.getContext('2d');ctx.fillStyle='#edf2e8ed';ctx.fillRect(0,0,512,96);
    ctx.font='bold 38px sans-serif';ctx.fillStyle='#355944';ctx.textAlign='center';ctx.fillText('清洁工具固定归位区',256,62);
    const label=new THREE.Sprite(new THREE.SpriteMaterial({map:new THREE.CanvasTexture(canvas),depthTest:false,transparent:true}));
    label.position.set(-.65,-3.65,.1);label.scale.set(1.8,.34,1);scene.add(label);mapLabels.push(label);
  }
  const printerModel = createLargePrinter(scene, sim.config.printer.rack.pos);
  const rackBody = sim.bodies.printed_shelf;
  const routeLine=new THREE.Line(new THREE.BufferGeometry(),new THREE.LineBasicMaterial({color:0x13cdd0})); scene.add(routeLine);
  let routeVersion=-1, following=false, cameraMode='overview';
  controls.addEventListener('start',()=>preset('free'));
  function preset(name) {
    mapLabels.forEach(label=>label.visible=name==='overview');
    cameraMode=name; following=name==='follow';
    container.dispatchEvent(new CustomEvent('camera-mode-change',{detail:name}));
    if(following || name==='free')return;
    const presets = {
      overview: [[18, -16, 19], [5.3, 3.15, .25]],
      sweep: [[3.25, -2.65, 3], [.25, 0, .85]],
      table: [[3.7, -2.6, 3.0], [1.70, .50, .90]],
      printer: [[-.1, -4.3, 2.7], [1.95, -1.90, 1.10]],
      sofa: [[.8, -2.6, 2.8], [-1.3, 1.65, .75]],
    };
    const printer=sim.config.printer.rack.pos;presets.printer=[[printer[0]-2.1,printer[1]-2.3,2.7],[printer[0],printer[1],1.1]];
    const room=sim.config.layout.rooms.find(r=>r.id===name);
    const center=room ? [(room.bounds[0]+room.bounds[1])/2,(room.bounds[2]+room.bounds[3])/2] : null;
    const p = presets[name] || (room ? [[center[0]+3.5,center[1]-4.8,5.5],[...center,.35]] : presets.overview);
    camera.position.set(...p[0]); controls.target.set(...p[1]); controls.update();
  }
  function resize() {
    const { width, height } = container.getBoundingClientRect();
    renderer.setSize(width, height, false); camera.aspect = width / height; camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container); preset('overview');
  function render() {
    const d = sim.data;
    const planning=sim.state.planning;
    if(routeVersion!==planning.sensorSamples){routeVersion=planning.sensorSamples;routeLine.geometry.dispose();routeLine.geometry=new THREE.BufferGeometry().setFromPoints((planning.route??[]).map(p=>new THREE.Vector3(p[0],p[1],.025)));}
    routeLine.visible=sim.state.running && planning.route?.length>1;
    for (let i = 0; i < meshes.length; i++) {
      const mesh = meshes[i]; if (!mesh) continue;
      const p = i * 3, q = i * 9, r = d.geom_xmat;
      matrix.set(r[q], r[q + 1], r[q + 2], d.geom_xpos[p], r[q + 3], r[q + 4], r[q + 5], d.geom_xpos[p + 1], r[q + 6], r[q + 7], r[q + 8], d.geom_xpos[p + 2], 0, 0, 0, 1);
      mesh.matrix.copy(matrix); mesh.matrixWorldNeedsUpdate = true;
    }
    const printer = sim.state.printer;
    const printing = printer.phase === '打印中';
    // 逐层显露物理打印件；制造期间由仿真固定，冷却后释放自由刚体。
    for (let i = 0; i < meshes.length; i++) {
      if (meshes[i] && m.geom_bodyid[i] === rackBody) {
        const localTop = m.geom_pos[i * 3 + 2] - m.geom_size[i * 3 + 2];
        meshes[i].visible = printer.rackReleased || (printer.progress > 0 && localTop < -.13 + printer.progress * .31);
      }
    }
    printerModel.update(printer, sim.data.time);
    if(following){const b=sim.navigationMap().base;camera.position.lerp(new THREE.Vector3(b[0]+3,b[1]-3.8,5),.08);controls.target.lerp(new THREE.Vector3(b[0]+.4,b[1]+.25,.6),.08);}
    controls.update(); renderer.render(scene, camera);
  }
  return { render, preset, camera, controls, renderer, scene, meshes, printerModel, get cameraMode(){return cameraMode;} };
}
