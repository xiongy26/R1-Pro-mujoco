// Display the same world coordinates and obstacle map used by navigation.
export function createMinimap(container, sim) {
  const canvas=container.querySelector('canvas'), ctx=canvas.getContext('2d');
  const badge=container.querySelector('[data-map-badge]'), caption=container.querySelector('[data-map-caption]');
  const toggle=container.querySelector('button');
  let collapsed=false,lastPaused=false;
  toggle.onclick=()=>{collapsed=!collapsed;container.classList.toggle('collapsed',collapsed);toggle.setAttribute('aria-expanded',String(!collapsed));toggle.textContent=collapsed?'＋':'−';toggle.title=collapsed?'展开导航小地图':'收起导航小地图';render();};
  function render(paused=lastPaused) {
    lastPaused=paused;
    const state=sim.state, map=sim.navigationMap();
    badge.textContent=state.error?'已停止':paused?'已暂停':state.running?(map.route.length?'导航中':'操作中'):'待命';
    badge.classList.toggle('error',!!state.error);
    const length=map.route.slice(1).reduce((s,p,i)=>s+Math.hypot(p[0]-map.route[i][0],p[1]-map.route[i][1]),0);
    caption.textContent=map.goal?`目标 (${map.goal[0].toFixed(2)}, ${map.goal[1].toFixed(2)}) · 路径 ${length.toFixed(1)} m`:'世界坐标 · 障碍观测与主场景同步';
    if(collapsed)return;
    const {width,height}=canvas.getBoundingClientRect();if(!width||!height)return;
    const dpr=Math.min(window.devicePixelRatio||1,2), w=Math.round(width*dpr), h=Math.round(height*dpr);
    if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}
    ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
    const bounds=[-3.25,3.7,-2.85,2.95], scale=Math.min((width-28)/(bounds[1]-bounds[0]),(height-30)/(bounds[3]-bounds[2]));
    const ox=(width-scale*(bounds[1]-bounds[0]))/2, oy=(height-scale*(bounds[3]-bounds[2]))/2;
    const point=p=>[ox+(p[0]-bounds[0])*scale,oy+(bounds[3]-p[1])*scale];
    ctx.fillStyle='#f7faf4';ctx.fillRect(0,0,width,height);
    ctx.save();ctx.beginPath();ctx.rect(ox,oy,(bounds[1]-bounds[0])*scale,(bounds[3]-bounds[2])*scale);ctx.clip();
    ctx.strokeStyle='#e3eadf';ctx.lineWidth=.7;
    for(let x=-3;x<=3;x++){const p=point([x,0]);ctx.beginPath();ctx.moveTo(p[0],oy);ctx.lineTo(p[0],height-oy);ctx.stroke();}
    for(let y=-2;y<=2;y++){const p=point([0,y]);ctx.beginPath();ctx.moveTo(ox,p[1]);ctx.lineTo(width-ox,p[1]);ctx.stroke();}
    // Rounded expansion matches the navigation safety margin around each AABB.
    ctx.fillStyle='#d5e4cb80';
    for(const o of map.obstacles){const p=point([o.x-o.hx-.28,o.y+o.hy+.28]);ctx.beginPath();ctx.roundRect(p[0],p[1],(o.hx*2+.56)*scale,(o.hy*2+.56)*scale,.28*scale);ctx.fill();}
    ctx.fillStyle='#a8b8a4';ctx.strokeStyle='#8b9f88';ctx.lineWidth=.65;
    for(const o of map.obstacles){const p=point([o.x-o.hx,o.y+o.hy]);ctx.fillRect(p[0],p[1],Math.max(1,o.hx*2*scale),Math.max(1,o.hy*2*scale));ctx.strokeRect(p[0],p[1],Math.max(1,o.hx*2*scale),Math.max(1,o.hy*2*scale));}
    if(map.route.length>1){
      ctx.beginPath();map.route.forEach((p,i)=>{const q=point(p);i?ctx.lineTo(...q):ctx.moveTo(...q);});
      ctx.lineCap='round';ctx.lineJoin='round';ctx.strokeStyle='#ffffff';ctx.lineWidth=5;ctx.stroke();ctx.strokeStyle='#118d8b';ctx.lineWidth=2.5;ctx.stroke();
    }
    if(map.goal){const p=point(map.goal);ctx.fillStyle='#d2883e';ctx.strokeStyle='#fff';ctx.lineWidth=1.5;ctx.beginPath();ctx.arc(...p,5,0,Math.PI*2);ctx.fill();ctx.stroke();ctx.beginPath();ctx.moveTo(p[0]-7,p[1]);ctx.lineTo(p[0]+7,p[1]);ctx.moveTo(p[0],p[1]-7);ctx.lineTo(p[0],p[1]+7);ctx.strokeStyle='#c17c34';ctx.lineWidth=1;ctx.stroke();}
    const p=point(map.base);ctx.fillStyle='#284b3a20';ctx.strokeStyle=state.error?'#ad5139':'#284b3a';ctx.lineWidth=1.3;ctx.beginPath();ctx.arc(...p,.28*scale,0,Math.PI*2);ctx.fill();ctx.stroke();
    ctx.save();ctx.translate(...p);ctx.rotate(-map.base[2]);ctx.beginPath();ctx.moveTo(8,0);ctx.lineTo(-5,-5);ctx.lineTo(-2,0);ctx.lineTo(-5,5);ctx.closePath();ctx.fillStyle='#244e39';ctx.strokeStyle='#fff';ctx.lineWidth=1;ctx.fill();ctx.stroke();ctx.restore();ctx.restore();
    ctx.strokeStyle='#71856e';ctx.fillStyle='#71856e';ctx.lineWidth=1;ctx.font='9px system-ui';ctx.beginPath();ctx.moveTo(14,height-12);ctx.lineTo(14+scale,height-12);ctx.moveTo(14,height-15);ctx.lineTo(14,height-9);ctx.moveTo(14+scale,height-15);ctx.lineTo(14+scale,height-9);ctx.stroke();ctx.fillText('1 m',18+scale,height-9);ctx.fillText('↑ +Y',width-42,13);
  }
  return {render};
}
