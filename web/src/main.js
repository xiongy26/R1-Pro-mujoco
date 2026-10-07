import {createSimulation} from './simulation.js';
import {createMinimap} from './minimap.js';
import {createViewer} from './viewer.js';
const $=id=>document.getElementById(id);
async function main(){
 const read=async path=>{const r=await fetch('/'+path);if(!r.ok)throw Error(`${path}: HTTP ${r.status}`);return new Uint8Array(await r.arrayBuffer());};
 const sim=await createSimulation(read,p=>{$('load-progress').value=p;$('load-text').textContent=`加载机器人网格 ${Math.round(p*100)}%`;});
 const viz=createViewer($('viewport'),sim);const minimap=createMinimap($('navigation-minimap'),sim);let paused=false,selected='sweep',speed=1,acc=0,last=performance.now(),fps=0,frames=0,fpsTime=last,mapTime=0;
 const update=()=>{minimap.render(paused);const s=sim.state;$('status').textContent=s.error||s.status;$('status').classList.toggle('error',!!s.error);$('stage-status').textContent=paused?'已暂停':s.status;$('planning-status').textContent=`${s.planning.sensor.startsWith('external')?'外部观测':'理想仿真观测'} · 重规划 ${s.planning.replans} 次 · 障碍 ${s.planning.obstacles} · 末端误差 ${(s.planning.trackingError*100).toFixed(1)} cm`;$('time').textContent=sim.data.time.toFixed(1)+' s';$('task-progress').style.width=s.progress*100+'%';$('lift').innerHTML=(s.lifted*100).toFixed(1)+' <em>cm</em>';$('cleaned').textContent=s.cleaned+' / '+s.debrisTotal;$('organized').textContent=s.organized+' / '+(['desk','sofa'].includes(s.mode)?3:6);$('ground').innerHTML=s.toolGroundSeconds.toFixed(1)+' <em>s</em>';$('printer-phase').textContent=s.printer.phase+' · '+Math.round(s.printer.progress*100)+'%';$('printer-progress').value=s.printer.progress;const events=sim.history.slice(-6);$('log').replaceChildren(...(events.length?events:[{time:0,label:'模型就绪，选择任务后开始'}]).map(e=>{const li=document.createElement('li');li.textContent=e.time.toFixed(1)+'s · '+e.label;return li;}));};
 document.querySelectorAll('[data-task]').forEach(b=>b.onclick=()=>{selected=b.dataset.task;document.querySelectorAll('[data-task]').forEach(x=>x.classList.toggle('selected',x===b));sim.reset($('shelf-available').checked);paused=false;$('pause').textContent='暂停';acc=0;update();});
 $('start').onclick=()=>{const view=selected==='all'?'overview':selected==='desk'?'table':selected==='print'?'printer':selected;viz.preset(view);document.querySelectorAll('[data-view]').forEach(b=>b.classList.toggle('active',b.dataset.view===view));sim.start(selected,{shelfAvailable:$('shelf-available').checked});paused=false;acc=0;$('pause').textContent='暂停';};
 $('pause').onclick=()=>{paused=!paused;acc=0;$('pause').textContent=paused?'继续':'暂停';};
 $('reset').onclick=()=>{sim.reset($('shelf-available').checked);paused=false;acc=0;$('pause').textContent='暂停';update();};
 $('shelf-available').onchange=()=>{sim.reset($('shelf-available').checked);acc=0;update();};
 $('speed').onchange=e=>{speed=Number(e.target.value);acc=0;};
 document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>{viz.preset(b.dataset.view);document.querySelectorAll('[data-view]').forEach(x=>x.classList.toggle('active',x===b));});
 window.addEventListener('keydown',e=>{if(e.code==='Space'&&!['SELECT','BUTTON','INPUT'].includes(document.activeElement.tagName)){e.preventDefault();$('pause').click();}});
 function frame(now){const dt=Math.min(.05,(now-last)/1000);last=now;
  if(!paused){acc=Math.min(.15,acc+dt*speed);let n=0;while(acc>=sim.model.opt.timestep&&n++<75){sim.step();acc-=sim.model.opt.timestep;}}
  viz.render();if(now-mapTime>=100){minimap.render(paused);mapTime=now;}frames++;if(now-fpsTime>500){fps=frames*1000/(now-fpsTime);frames=0;fpsTime=now;$('fps').textContent=paused?'已暂停':Math.round(fps)+' FPS';update();}requestAnimationFrame(frame);
 }
 $('version').textContent=sim.mj.mj_versionString();for(const id of ['start','pause','reset'])$(id).disabled=false;$('loading').remove();update();requestAnimationFrame(frame);
 window.__home={sim,viz,minimap,get paused(){return paused;},drive(seconds){for(let n=0;n<Math.round(seconds/sim.model.opt.timestep);n++)sim.step();update();viz.render();return sim.state;},pause(value=true){paused=value;acc=0;$('pause').textContent=paused?'继续':'暂停';update();}};
}
main().catch(e=>{console.error(e);$('load-text').textContent='加载失败：'+e.message;$('load-text').classList.add('error');});
