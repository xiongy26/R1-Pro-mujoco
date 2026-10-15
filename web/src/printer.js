import * as THREE from 'three';

// 米制参数化工业 FDM 打印机；机械传动、面板和开门动画共用机柜坐标。
export function createLargePrinter(scene, position = [1.98,-1.95]) {
  const machine = new THREE.Group(); machine.position.set(position[0],position[1],0); scene.add(machine);
  const paint = new THREE.MeshStandardMaterial({color:0x30383e,roughness:.42,metalness:.45});
  const silver = new THREE.MeshStandardMaterial({color:0xa6afb6,roughness:.28,metalness:.85});
  const black = new THREE.MeshStandardMaterial({color:0x171c20,roughness:.62,metalness:.2});
  const teal = new THREE.MeshStandardMaterial({color:0x377d7a,roughness:.5});
  const glass = new THREE.MeshPhysicalMaterial({color:0xbedcde,transparent:true,opacity:.14,roughness:.12,metalness:0,depthWrite:false,side:THREE.DoubleSide});
  const add = (geometry, material, pos, parent=machine) => {
    const mesh = new THREE.Mesh(geometry,material); mesh.position.set(...pos); mesh.castShadow = material !== glass; mesh.receiveShadow=true; parent.add(mesh);return mesh;
  };
  const box = (size,pos,mat=paint,parent=machine)=>add(new THREE.BoxGeometry(...size),mat,pos,parent);
  const cyl = (radius,length,pos,mat=silver,parent=machine,axis='z')=>{
    const g=new THREE.CylinderGeometry(radius,radius,length,32);if(axis==='z')g.rotateX(Math.PI/2);if(axis==='x')g.rotateZ(Math.PI/2);return add(g,mat,pos,parent);
  };
  const line = (points,radius=.006,mat=black,parent=machine)=>add(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points.map(p=>new THREE.Vector3(...p))),40,radius,8,false),mat,[0,0,0],parent);
  const textPanel = (width,height,draw,pos,rotation,parent=machine)=>{
    const cv=document.createElement('canvas');cv.width=1024;cv.height=512;draw(cv.getContext('2d'));
    const m=new THREE.MeshStandardMaterial({map:new THREE.CanvasTexture(cv),roughness:.6,emissive:0x193533,emissiveIntensity:.25});
    const mesh=add(new THREE.PlaneGeometry(width,height),m,pos,parent);mesh.rotation.set(...rotation);return mesh;
  };
  // 分体钣金机柜、脚垫、门缝和底部检修门。
  box([1.10,1.04,.61],[0,0,.37]);box([1.08,1.02,.08],[0,0,.055],black);
  for(const x of [-.44,.44])for(const y of [-.42,.42])cyl(.055,.035,[x,y,.018],black);
  box([.012,.87,.44],[-.557,0,.37],black);box([.008,.83,.40],[-.567,0,.37],paint);
  for(const y of [-.35,.35])for(const z of [.20,.54])cyl(.008,.008,[-.576,y,z],silver,machine,'x');
  for(let i=0;i<14;i++)box([.008,.012,.11],[-.574,-.23+i*.035,.31],black);
  box([1.12,1.06,.07],[0,0,.705],silver);
  // 暗色框架、侧面透明观察窗、后部钣金与独立顶罩。
  for(const x of [-.53,.53])for(const y of [-.49,.49]){
    box([.045,.045,1.13],[x,y,1.30],paint);
    box([.005,.012,1.01],[x-.025,y,1.30],silver);
  }
  box([.035,1.0,1.12],[.55,0,1.31],paint);
  for(const y of [-.515,.515]){
    box([1.05,.025,.09],[0,y,.80]);box([1.05,.025,.09],[0,y,1.82]);
    box([.99,.009,.91],[0,y,1.31],glass);
  }
  box([1.12,1.07,.10],[0,0,1.93],paint);
  box([.87,.82,.014],[0,0,1.991],black);
  for(let i=0;i<12;i++)box([.57,.012,.004],[.08,-.27+i*.048,2.001],paint);
  // 热床是薄弹簧钢板，下面是独立加热器、调平弹簧和 Z 轴平台。
  box([.94,.80,.021],[0,0,.715],black);box([.89,.75,.006],[0,0,.747],silver);
  box([.86,.72,.012],[0,0,.735],paint);
  for(const x of [-.39,.39])for(const y of [-.32,.32]){
    cyl(.016,.032,[x,y,.688],silver);cyl(.023,.014,[x,y,.665],black);
    for(let z=.677;z<.705;z+=.007)add(new THREE.TorusGeometry(.018,.002,5,16),silver,[x,y,z]);
  }
  for(const x of [-.43,.43]) for(const y of [-.39,.39]){
    cyl(.011,1.01,[x,y,1.28]);cyl(.008,1.01,[x+.05,y,1.28]);
    for(let z=.79;z<1.78;z+=.014)add(new THREE.TorusGeometry(.009,.0015,5,12),silver,[x+.05,y,z]);
    box([.07,.10,.055],[x+.01,y,.70],black);
    box([.09,.09,.085],[x+.05,y,1.82],black);
  }
  // Y 导轨固定，X 横梁跟随打印头所在行；皮带与滑块可辨识。
  const zFrame=new THREE.Group();machine.add(zFrame);
  for(const y of [-.425,.425]){
    box([.94,.035,.045],[0,y,0],silver,zFrame);
    box([.94,.009,.012],[0,y-.023,.015],black,zFrame);
  }
  const gantry=new THREE.Group();machine.add(gantry);
  box([.046,.86,.047],[0,0,0],silver,gantry);
  box([.012,.84,.014],[-.029,0,.017],black,gantry);
  for(const y of [-.42,.42]){
    box([.085,.085,.068],[0,y,0],black,gantry);cyl(.019,.043,[0,y,.036],silver,gantry);
  }
  const carriage=new THREE.Group();gantry.add(carriage);
  box([.095,.11,.032],[0,0,-.035],silver,carriage);
  box([.085,.085,.13],[-.012,0,-.110],paint,carriage);
  box([.004,.057,.012],[-.058,0,-.077],teal,carriage);
  box([.052,.075,.04],[-.018,0,-.189],silver,carriage);
  const hotend = add(new THREE.ConeGeometry(.013,.029,24),new THREE.MeshStandardMaterial({color:0xbfa36d,metalness:.8,roughness:.27}),[-.018,0,-.219],carriage);hotend.rotation.x=-Math.PI/2;
  for(let z=-.145;z<-.07;z+=.011)box([.07,.092,.004],[-.018,0,z],silver,carriage);
  box([.025,.079,.078],[-.067,0,-.110],paint,carriage);
  const fan=cyl(.031,.008,[-.082,0,-.110],black,carriage,'x');
  for(let i=0;i<7;i++){
    const blade=box([.010,.029,.007],[-.090,0,-.110],silver,carriage);blade.position.y=Math.cos(i*2*Math.PI/7)*.013;blade.position.z=-.110+Math.sin(i*2*Math.PI/7)*.013;blade.rotation.x=i*2*Math.PI/7;
  }
  line([[.03,0,-.07],[.08,.02,.10],[.24,.06,.24],[.43,.12,.24]],.009,black,carriage);
  // 喷头 Z 滑台和拖链：打印时下降，取件时回到机柜上方。
  for(const y of [-.42,.42])box([.045,.065,.065],[0,y,0],paint,gantry);
  const chain=new THREE.Group();machine.add(chain);
  for(let i=0;i<26;i++)box([.019,.037,.017],[0,i*.02,0],black,chain);
  // 线轴有法兰、中心孔、卷绕材料和穿孔，固定在机柜侧面的支架上。
  box([.025,.20,.045],[.20,-.565,1.45],paint);
  cyl(.022,.22,[.20,-.66,1.46],silver,machine,'y');
  const spool=new THREE.Group();spool.position.set(.20,-.66,1.46);spool.rotation.x=Math.PI/2;machine.add(spool);
  for(const z of [-.065,.065]){
    add(new THREE.TorusGeometry(.132,.010,8,48),black,[0,0,z],spool);
    for(let i=0;i<8;i++){
      const a=i*Math.PI/4;const spoke=box([.095,.016,.009],[Math.cos(a)*.078,Math.sin(a)*.078,z],black,spool);spoke.rotation.z=a;
    }
  }
  cyl(.113,.12,[0,0,0],teal,spool);
  for(let z=-.055;z<.056;z+=.005)add(new THREE.TorusGeometry(.113,.0013,4,48),silver,[0,0,z],spool);
  cyl(.033,.16,[0,0,0],black,spool);
  line([[.20,-.66,1.56],[.18,-.62,1.84],[.34,-.37,1.97],[.43,-.08,1.83]],.004,teal);
  // 前门沿侧边铰接，打印时闭合，冷却后打开供机器人取件。
  const door=new THREE.Group();door.position.set(-.565,.475,.755);machine.add(door);
  box([.024,.94,1.07],[0,-.47,.535],glass,door);
  for(const y of [0,-.94])box([.032,.029,1.09],[0,y,.535],paint,door);
  for(const z of [0,1.07])box([.032,.94,.035],[0,-.47,z],paint,door);
  box([.045,.036,.22],[-.049,-.81,.50],silver,door);
  for(const z of [.15,.88])cyl(.014,.073,[0,0,z],silver,door);
  const ledMaterial=new THREE.MeshStandardMaterial({color:0xdaf8ed,emissive:0xb7ede3,emissiveIntensity:1.5});
  box([.80,.012,.012],[0,-.455,1.79],ledMaterial);
  const chamberLight=new THREE.PointLight(0xe6fff7,.75,1.6,2);chamberLight.position.set(0,-.35,1.76);machine.add(chamberLight);
  textPanel(.60,.21,c=>{c.fillStyle='#30383e';c.fillRect(0,0,1024,512);c.fillStyle='#e9eeee';c.font='bold 84px sans-serif';c.fillText('R1 FAB',65,175);c.fillStyle='#aebfc0';c.font='36px sans-serif';c.fillText('LARGE FORMAT / ENCLOSED FDM',65,285);c.fillText('800 × 600 × 600 mm',65,365);},[-.580,0,.53],[Math.PI/2,-Math.PI/2,0]);
  const screenHousing=box([.047,.22,.17],[-.583,-.32,1.79],black);
  const screen=textPanel(.18,.13,c=>{c.fillStyle='#0d1b23';c.fillRect(0,0,1024,512);c.fillStyle='#57d9b8';c.font='bold 60px sans-serif';c.fillText('R1 FAB · READY',55,105);c.fillStyle='#dbe9e8';c.font='45px sans-serif';c.fillText('NOZZLE  210°C',55,215);c.fillText('BED        60°C',55,295);c.fillStyle='#4fb6a1';c.fillRect(55,355,890,30);},[-.609,-.32,1.79],[Math.PI/2,-Math.PI/2,0]);
  // 摄像头、急停按钮、电源线和背部排风口。
  box([.08,.035,.075],[.37,-.47,1.74],black);cyl(.016,.020,[.37,-.49,1.74],silver,machine,'y');
  cyl(.028,.025,[-.585,.39,1.80],new THREE.MeshStandardMaterial({color:0xb94738,roughness:.35}),machine,'x');
  for(let i=0;i<9;i++)box([.006,.42,.012],[.574,0,1.40+i*.027],black);
  line([[.57,.35,.25],[.66,.36,.12],[.65,.34,.025],[.84,.55,.015]],.008,black);
  let angle=0, lastTime=0, displayKey="";
  return {update(printer,time,dt=.016){
    dt=Math.max(dt,Math.min(1,Math.abs(time-lastTime)));lastTime=time;
    const printing=printer.phase==='打印中';
    const manufactured=printer.rackReleased && printer.phase!=='已有置物架';
    const displayPercent=Math.round(printer.progress*100);
    const key=printer.phase+displayPercent;
    if(key!==displayKey){
      displayKey=key;
      const c=screen.material.map.image.getContext('2d');
      c.fillStyle='#0d1b23';c.fillRect(0,0,1024,512);
      c.fillStyle='#57d9b8';c.font='bold 55px sans-serif';
      c.fillText(printing ? 'PRINTING · '+displayPercent+'%' : printer.phase==='冷却中' ? 'COOLING' : manufactured ? 'JOB COMPLETE' : 'R1 FAB · READY',55,100);
      c.fillStyle='#dbe9e8';c.font='42px sans-serif';
      c.fillText('NOZZLE   '+(printing?'210':printer.phase==='冷却中'?'95':'25')+'°C',55,210);
      c.fillText('BED           '+(printing?'60':printer.phase==='冷却中'?'35':'25')+'°C',55,290);
      c.fillStyle='#263e44';c.fillRect(55,355,890,26);c.fillStyle='#4fb6a1';c.fillRect(55,355,890*printer.progress,26);
      c.fillStyle='#9ab4bb';c.font='31px sans-serif';c.fillText('STORAGE SHELF / PLA',55,450);
      screen.material.map.needsUpdate=true;
    }
    const access=manufactured;
    const target=access ? -Math.PI*.65 : 0;angle+=(target-angle)*Math.min(1,dt*5);door.rotation.z=angle;
    const x=printing ? .18*Math.sin(time*6) : .35;
    const y=printing ? .27*Math.sin(time*2) : .30;
    const tipZ=printing ? .766+printer.progress*.29 : 1.48;
    zFrame.position.z=tipZ+.2335;
    gantry.position.set(x,0,tipZ+.2335);carriage.position.y=y;
    chain.position.set(x+.03,-.42,tipZ+.28);
    return {doorAngle:angle};
  },machine};
}
