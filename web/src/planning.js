// Binary min-heap keyed by the second tuple element; keeps A* expansion O(log n)
// instead of sorting the whole open list on every pop.
class MinHeap {
  constructor(){this.a=[];}
  get size(){return this.a.length;}
  push(x){const a=this.a;a.push(x);let i=a.length-1;while(i>0){const p=(i-1)>>1;if(a[p][0]<=a[i][0])break;[a[p],a[i]]=[a[i],a[p]];i=p;}}
  pop(){const a=this.a;if(!a.length)return null;const top=a[0],last=a.pop();if(a.length){a[0]=last;let i=0;for(;;){const l=2*i+1,r=l+1;let m=i;if(l<a.length&&a[l][0]<a[m][0])m=l;if(r<a.length&&a[r][0]<a[m][0])m=r;if(m===i)break;[a[m],a[i]]=[a[i],a[m]];i=m;}}return top;}
}

// Online occupancy planning from a sensor snapshot; no scene-specific waypoints.
export function planPath(start, goal, obstacles, radius = .28, resolution = .08, bounds = [-2.9,3.7,-2.7,2.7]) {
  const lo = [bounds[0],bounds[2]], hi = [bounds[1],bounds[3]];
  if(![start,goal].every(p=>Array.isArray(p)&&p.length>=2&&p.slice(0,2).every((v,k)=>Number.isFinite(v)&&v>=lo[k]&&v<=hi[k]))) return null;
  const blocked = p => obstacles.some(o => Math.hypot(Math.max(0, Math.abs(p[0]-o.x)-o.hx), Math.max(0, Math.abs(p[1]-o.y)-o.hy)) < radius);
  const clear = (a,b) => { const n=Math.ceil(Math.hypot(b[0]-a[0],b[1]-a[1])/.025); for(let i=0;i<=n;i++) if(blocked(a.map((v,k)=>v+(b[k]-v)*i/Math.max(1,n)))) return false; return true; };
  if (blocked(start) || blocked(goal)) return null;
  if (clear(start,goal)) return [start,goal];
  const cell=p=>p.map((v,k)=>Math.round((v-lo[k])/resolution));
  const point=c=>c.map((v,k)=>lo[k]+v*resolution), key=c=>c.join(',');
  const s=cell(start), g=cell(goal), open=new MinHeap(), costs=new Map([[key(s),0]]), parents=new Map(), closed=new Set();
  open.push([Math.hypot(s[0]-g[0],s[1]-g[1]),s]);
  let end=null;
  while(open.size) {
    const entry=open.pop(), c=entry[1], ck=key(c);
    if(closed.has(ck)) continue; closed.add(ck);
    if(c[0]===g[0] && c[1]===g[1]) {end=c;break;}
    for(let x=-1;x<=1;x++) for(let y=-1;y<=1;y++) {
      if(!x&&!y) continue;
      const n=[c[0]+x,c[1]+y], p=point(n), nk=key(n);
      if(p.some((v,k)=>v<lo[k]||v>hi[k]) || closed.has(nk) || !clear(point(c),p)) continue;
      const cost=costs.get(ck)+Math.hypot(x,y);
      if(cost<(costs.get(nk)??Infinity)){costs.set(nk,cost);parents.set(nk,c);open.push([cost+Math.hypot(n[0]-g[0],n[1]-g[1]),n]);}
    }
  }
  if(!end) return resolution>.04 ? planPath(start,goal,obstacles,radius,.04,bounds) : null;
  const route=[goal]; for(let c=end;parents.has(key(c));c=parents.get(key(c))) route.unshift(point(c)); route.unshift(start);
  if(!clear(start,route[1]) || !clear(route.at(-2),goal)) return null;
  const smooth=[start]; let i=0; while(i<route.length-1){let j=route.length-1;while(j>i+1&&!clear(route[i],route[j]))j--;smooth.push(route[j]);i=j;}
  return smooth;
}

// Geometry-derived simulated range sensor. Only collidable geometry in the base
// height band is measured. No stored object initial positions enter this map.
export function observeObstacles(model, data, robotBodies, excludedBodies = new Set(), heightBand = .64) {
  const out=[];
  for(let g=0;g<model.ngeom;g++) {
    if(!model.geom_contype[g] || robotBodies.has(model.geom_bodyid[g]) || excludedBodies.has(model.geom_bodyid[g]) || model.geom_type[g]===0) continue;
    const p=data.geom_xpos.slice(g*3,g*3+3), s=model.geom_size.slice(g*3,g*3+3), r=data.geom_xmat.slice(g*9,g*9+9);
    // Conservative oriented box projection (sphere/capsule/cylinder bounds).
    const type=model.geom_type[g]; let ext=Array.from(s);
    if(type===2) ext=[s[0],s[0],s[0]];
    if(type===3 || type===5) ext=[s[0],s[0],s[1]+(type===3?s[0]:0)];
    if(type===7) {
      const a=model.geom_aabb.slice(g*6,g*6+6); ext=Array.from(a.slice(3));
      for(let k=0;k<3;k++)p[k]+=r[k*3]*a[0]+r[k*3+1]*a[1]+r[k*3+2]*a[2];
    }
    const e=[0,1,2].map(k=>ext.reduce((a,v,j)=>a+Math.abs(r[k*3+j])*v,0));
    if(p[2]+e[2]<.08 || p[2]-e[2]>heightBand) continue;
    out.push({id:g,x:p[0],y:p[1],hx:e[0],hy:e[1]});
  }
  return out;
}

export function blendRotation(a,b,t) {
  const quaternion=m=>{
    const trace=m[0]+m[4]+m[8];let q;
    if(trace>0){const s=Math.sqrt(trace+1)*2;q=[s/4,(m[7]-m[5])/s,(m[2]-m[6])/s,(m[3]-m[1])/s];}
    else if(m[0]>m[4]&&m[0]>m[8]){const s=Math.sqrt(1+m[0]-m[4]-m[8])*2;q=[(m[7]-m[5])/s,s/4,(m[1]+m[3])/s,(m[2]+m[6])/s];}
    else if(m[4]>m[8]){const s=Math.sqrt(1+m[4]-m[0]-m[8])*2;q=[(m[2]-m[6])/s,(m[1]+m[3])/s,s/4,(m[5]+m[7])/s];}
    else {const s=Math.sqrt(1+m[8]-m[0]-m[4])*2;q=[(m[3]-m[1])/s,(m[2]+m[6])/s,(m[5]+m[7])/s,s/4];}
    const norm=Math.hypot(...q);return q.map(v=>v/norm);
  };
  const x=quaternion(a);let y=quaternion(b), dot=x.reduce((s,v,i)=>s+v*y[i],0);
  if(dot<0){y=y.map(v=>-v);dot=-dot;}
  const angle=Math.acos(Math.min(1,dot)), den=Math.sin(angle);
  const q=x.map((v,i)=>dot>.9995?v*(1-t)+y[i]*t:(v*Math.sin((1-t)*angle)+y[i]*Math.sin(t*angle))/den);
  const norm=Math.hypot(...q),[w,u,v,z]=q.map(x=>x/norm);
  return [1-2*(v*v+z*z),2*(u*v-z*w),2*(u*z+v*w),2*(u*v+z*w),1-2*(u*u+z*z),2*(v*z-u*w),2*(u*z-v*w),2*(v*z+u*w),1-2*(u*u+v*v)];
}
