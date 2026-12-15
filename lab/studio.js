const $=id=>document.getElementById(id),A='#b83c20',B='#14669a',D='#657273',F=x=>x.toFixed(2)
let leadDistance=[]
let closeup=true,real=false, cfg={v:8,len:30,a:4,b:8,ep:0}, sets, series, t=0,end=0,peak=0,rate=1,playing=false,last=0,frame,step,plots
const clamp=(x,l,h)=>Math.max(l,Math.min(h,x)), tag=(a,b)=>'<div class="tag"><span>'+a+'</span><span>'+b+'</span></div>'
const span=(a,b)=>'<span class="a">'+a+'</span> <span class="b">'+b+'</span>'
function table(labels,rows){
 return '<table><thead><tr>'+labels.map(x=>'<th>'+x+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(x=>'<td>'+x+'</td>').join('')+'</tr>').join('')+'</tbody></table>'
}
$('matrix').onclick=e=>{
 if(e.target.dataset.v){cfg.v=+e.target.dataset.v;cfg.len=+e.target.dataset.l;load()}
}
function group(id,name,opts){
 return '<div><label>'+name+'</label><div class="seg '+id+'">'+opts.map(n=>'<button class="'+(cfg[id]==n?'on':'')+'" data-key="'+id+'" data-value="'+n+'">'+n+'</button>').join('')+'</div></div>'
}
function load(){
 stop()
 $('lane').className=real?'':'on';$('road').className=real?'on':''
 $('matrix').className=real?'stats':''; $('zoom').hidden=real
 $('controls').className=real?'':'grid'
 if(!real){
  sets=[cfg.a,cfg.b].map(n=>data.tracks[[cfg.v,cfg.len,n].join('-')])
  series=sets.map(s=>s.trace)
  plots=[series.map(a=>a.map(r=>r[3])),series.map(a=>a.map(r=>r[4]))]
  $('controls').innerHTML=group('v','Speed (m/s)',[6,8,12])+group('len','Length (m)',[24,30,42])+group('a','<span class="a">A</span> Lookahead (m)',[4,6,8])+group('b','<span class="b">B</span> Lookahead (m)',[4,6,8])
  const [a,b]=sets,aa=a.bend_rmse_m,bb=b.bend_rmse_m
  $('heading').textContent='Lane change results'
  $('summary').innerHTML=table(['Lookahead','RMSE (cm)','Peak error (cm)','Peak steer (°)','Settling (s)'],sets.map((x,i)=>['<b class="'+(i?'b':'a')+'">'+(i?'B':'A')+' '+x.lookahead_m+' m</b>',F(x.bend_rmse_m*100),F(x.bend_peak_m*100),F(x.steer_peak_deg),x.after_bend_settle_s==null?'—':F(x.after_bend_settle_s)]))
  $('explore').innerHTML='Lateral RMSE <small>A / B in cm · Select a run</small>'
  $('source').textContent='Pure Pursuit / Linear tires / 3.5 m lane shift / 100 Hz'
  $('matrix').innerHTML=table(['Speed','24 m','30 m','42 m'],[6,8,12].map(v=>[v+' m/s',...[24,30,42].map(l=>{
    const [x,y]=[cfg.a,cfg.b].map(d=>data.tracks[[v,l,d].join('-')].bend_rmse_m*100)
    return '<button data-v="'+v+'" data-l="'+l+'" class="'+(cfg.v===v&&cfg.len===l?'current':'')+'" style="background:rgba(37,85,97,'+(.04+Math.max(x,y)*.010)+')">'+x.toFixed(1)+' / '+y.toFixed(1)+'</button>'
  })]))
  const [s,l]=[...sets].sort((a,b)=>a.lookahead_m-b.lookahead_m)
  $('verdict').innerHTML='Shortening the lookahead from '+l.lookahead_m+' m to '+s.lookahead_m+' m results in <em>'+change(s.bend_rmse_m,l.bend_rmse_m)+'</em> in lateral RMSE and '+change(s.steer_peak_deg,l.steer_peak_deg)+' in peak steering angle.'
  $('note').textContent='Dashed line = reference path · Ring = target · Colored trail = rear axle'
 }else{
  const roads=data.roads,r=roads[cfg.ep],a=r.trace,g=r.scores
  series=[a];plots=[[4,5,6].map(k=>a.map(x=>x[k])),[a.map(x=>x[2]),a.map(x=>x[3]),a.map(()=>a[0][2])]]
  $('controls').innerHTML='<label>Episodes by gap RMSE</label><select id="ep">'+roads.map((x,i)=>'<option value="'+i+'" '+(cfg.ep==i?'selected':'')+'>#'+(i+1)+' · Car '+x.id.split('-')[1]+' '+F(x.scores.gap[0])+' m</option>').join('')+'</select><div id="strip">'+roads.map((x,i)=>'<button data-key="ep" data-value="'+i+'" class="'+(i==cfg.ep?'on':'')+'" title="#'+(i+1)+' · '+F(x.scores.gap[0])+' m" style="height:'+100*x.scores.gap[0]/roads[0].scores.gap[0]+'%"></button>').join('')+'</div>'
  $('ep').onchange=e=>{cfg.ep=+e.target.value;load()}
  $('heading').textContent='Episode results'
  $('summary').innerHTML=table(['Model','Gap RMSE (m)','Gap bias (m)','Speed RMSE (m/s)'],[['IDM',F(g.gap[0]),F(g.gap[2]),F(g.speed[0])],['Constant speed',F(g.baseline_gap[0]),F(g.baseline_gap[2]),F(g.constant_speed[0])]])
  $('explore').textContent='RMSE across 41 episodes'
  $('matrix').innerHTML=table(['Model','Gap (m)','Speed (m/s)'],[['IDM',F(data.stats.gap[0]),F(data.stats.speed[0])],['Constant speed',F(data.stats.baseline_gap[0]),F(data.stats.constant_speed[0])]])
  $('source').textContent='FHWA NGSIM / US-101 / 10 Hz, interpolated playback / IDM beats constant speed on gap RMSE in '+roads.filter(x=>x.scores.gap[0]<x.scores.baseline_gap[0]).length+' of 41 episodes'
  $('verdict').innerHTML='Episode '+(cfg.ep+1)+' · IDM shows <em>'+change(g.gap[0],g.baseline_gap[0])+'</em> in gap RMSE relative to constant speed.'
  $('note').textContent='Leader at right · Outline = observed follower · Dotted line = constant speed · '+r.id
 }
 $('metric').textContent=real?'Net gap  /  m':'Lateral error  /  cm'
 $('metric2').textContent=real?'Follower speed  /  m/s':'Steering angle  /  °'
 step=series[0][1][0];end=series[0].length-1
 peak=0;let m=-1
 for(let i=0;i<=end;i++){
  const d=real?Math.abs(plots[0][0][i]-plots[0][1][i]):Math.max(...plots[0].map(a=>Math.abs(a[i])))
  if(d>m){peak=i;m=d}
 }
 if(real){
  leadDistance=[0]
  for(let i=1;i<=end;i++)leadDistance.push(leadDistance[i-1]+step*.5*(series[0][i-1][1]+series[0][i][1]))
 }
 $('time').step=real ? 0.01 : 1
 $('time').max=end;t=real?Math.round(end*.6):Math.round((12+cfg.len*.43)/cfg.v/step)
 draw()
}
function change(a,b){return (a>b?'an increase of ':'a decrease of ')+Math.abs(100*(1-a/b)).toFixed(1)+'%'}
function surface(id){
 const el=$(id),w=el.clientWidth,h=el.clientHeight,d=Math.min(2,devicePixelRatio)
 if(el.width!=Math.round(w*d)||el.height!=Math.round(h*d)){el.width=Math.round(w*d);el.height=Math.round(h*d)}
 const c=el.getContext('2d');c.setTransform(d,0,0,d,0,0);c.clearRect(0,0,w,h)
 return [c,w,h]
}
function stroke(c,pts,col,width=1,dash=[]){
 c.beginPath();for(const [x,y] of pts)c.lineTo(x,y)
 c.strokeStyle=col;c.lineWidth=width;c.setLineDash(dash);c.stroke();c.setLineDash([])
}
function text(c,s,x,y,col=D,size=12,align='left'){
 c.font='600 '+size+'px "Consolas","Microsoft YaHei",monospace';c.textAlign=align;c.fillStyle=col;c.fillText(s,x,y)
}
function box(c,x,y,w,h,r,color){
 c.beginPath();c.roundRect(x,y,w,h,r);c.fillStyle=color;c.fill()
}
function dot(c,x,y,r,color){
 c.beginPath();c.arc(x,y,r,0,Math.PI*2);c.fillStyle=color;c.fill()
}
// Local origin at the rear axle. Wheelbase 2.65 m.
function car(c,x,y,z,heading,col,ghost=false){
 c.save();c.translate(x,y);c.rotate(-heading);c.scale(z,z)
 if(ghost){
  c.beginPath();c.roundRect(-.85,-.91,4.45,1.82,.42);c.setLineDash([.25,.19]);c.lineWidth=.08;c.strokeStyle='#ff9168';c.stroke();c.restore();return
 }
 c.imageSmoothingEnabled=true;c.imageSmoothingQuality='high'
 c.shadowColor='#000b';c.shadowBlur=z*.24;c.shadowOffsetY=z*.12
 c.drawImage(vehicle,-.96,-1.176,4.68,2.352)
 c.restore()
}
const asphalt=document.createElement('canvas')
asphalt.width=asphalt.height=512
const ac=asphalt.getContext('2d'),grain=ac.createImageData(512,512)
let seed=452
function random(){seed=seed*16807%2147483647;return seed/2147483647}
for(let i=0;i<grain.data.length;i+=4){
 const g=random()*42+random()*24+20
 grain.data.set([g,g+1,g+3,255],i)
}
ac.putImageData(grain,0,0)
for(let i=0;i<3200;i++){
 ac.fillStyle=random()>.5?'#f0f0ed1a':'#0002';ac.fillRect(random()*512,random()*512,random()*4,random()*2)
}
// Keep the measurement grid intact. Only the display clock has fractional indices.
function rowAt(index){
 const i=Math.floor(index),f=index-i,rows=series[0]
 if(!f)return rows[i]
 return rows[i].map((v,k)=>v+f*(rows[i+1][k]-v))
}
function at(line){
 const i=Math.floor(t)
 return t===i?line[i]:line[i]+(t-i)*(line[i+1]-line[i])
}
function scene(){
 const [c,w,h]=surface('view'),half=h/2,zoom=!real&&closeup
 const cur=rowAt(t),z=real?Math.min(half/7.8,(w-36)/(Math.max(12,...plots[0][0],...plots[0][1])+13)):zoom?Math.min(half/6.35,w/15.8):Math.min(half/10.1,w/22)
 const x0=real?w-6*z-10:w*.33,origin=real?0:cur[1],X=x=>x0+(x-origin)*z
 const i=Math.floor(t)
 const distance=real?leadDistance[i]+(cur[1]+series[0][i][1])*.5*(t-i)*step:origin
 $('phase').textContent=real?'Δ '+F(cur[5]-cur[4])+' m':(origin<12?'Approach':origin<12+cfg.len?'Changing lanes':'Recovery')+'  '+F(origin)+' m'
 for(let j=0;j<2;j++){
  c.save();c.translate(0,half*(j+.5));c.beginPath();c.rect(0,-half/2,w,half);c.clip()
  const color=j?'#77d2ff':'#ff9168',r=real?cur:series[j][t],rh=real?half*.295:3.5*z,Y=y=>((zoom?cur[2]:1.75)-y)*z,offset=zoom?(cur[2]-1.75)*z:0
  c.fillStyle='#757e68';c.fillRect(0,-half/2,w,half)
  c.save();c.translate((x0-distance*z)%512,0);c.globalAlpha=.35;c.fillStyle=c.createPattern(asphalt,'repeat');c.fillRect(-512,-half/2,w+1024,half);c.restore()
  c.save();c.translate(0,offset)
  const grad=c.createLinearGradient(0,-rh,0,rh)
  grad.addColorStop(0,'#26292b');grad.addColorStop(.5,'#3d4144');grad.addColorStop(1,'#27292b')
  c.fillStyle=grad;c.fillRect(0,-rh,w,rh*2)
  c.save();c.beginPath();c.rect(0,-rh,w,rh*2);c.clip()
  c.translate((x0-distance*z)%512,0);c.globalAlpha=.46;c.fillStyle=c.createPattern(asphalt,'repeat');c.fillRect(-512,-rh,w+1024,rh*2);c.restore()
  for(let side of [-1,1]){
   stroke(c,[[0,side*rh],[w,side*rh]],'#eceadf',2)
   for(const [dy,col] of [[3,'#686862'],[9,'#33352e'],[12,'#c7c7ba'],[14,'#54574b'],[15,'#dcdcd8']]){
    stroke(c,[[0,side*(rh+dy)],[w,side*(rh+dy)]],col,dy===3?5:1.5)
   }
   for(let k of [.27,.73])stroke(c,[[0,side*rh*k],[w,side*rh*k]],'#17181824',z*.34)
  }
  for(let n=Math.floor((distance-x0/z)/5);n<=(distance+(w-x0)/z)/5;n++){
   const x=x0+(n*5-distance)*z
   if(!real)stroke(c,[[x,0],[x+z*2,0]],'#ebebe2ab',Math.max(2,z*.11))
   for(let side of [-1,1]){
    for(let p=0;p<4;p++){
      c.fillStyle=p%2?'#b2553d':'#dedcd0'
      c.fillRect(x+p*1.25*z,side*(rh+2),1.25*z+0.4,side*5)
    }
    if(!real && !zoom && side==1 && !(n%2))text(c,n*5+'m',x+3,half/2-4,'#fefdf9',10,'center')
   }
   stroke(c,[[x,-rh],[x,rh]],'#a7cae710')
  }
  c.restore()
  if(!real){
   const path=[]
   for(let x=0;x<=w+3;x+=3){
    const u=clamp(((x-x0)/z+origin-12)/cfg.len,0,1)
    path.push([x,Y(3.5*u**3*(10-15*u+6*u*u))])
   }
   for(const d of [12,12+cfg.len]){
    const x=X(d);stroke(c,[[x,offset-rh],[x,offset+rh]],'#c1e1ef44',1,[3,4])
    if(!zoom&&x>38&&x<w-38)text(c,d===12?'IN':'OUT',x,12-rh,D,11,'center')
   }
   stroke(c,path,'#e1edf5ad',1.7,[6,6])
   const tail=series[j].slice(Math.max(0,t-440),t+1).map(q=>[X(q[1]),Y(q[2])])
   const px=X(r[1]),py=Y(r[2]),tx=X(r[6]),ty=Y(r[7])
   stroke(c,tail,color,2.1);c.shadowBlur=0
   stroke(c,[[px,py],[tx,ty]],color,1.4,[4,3])
   dot(c,tx,ty,10,color+'32');dot(c,tx,ty,6,color);dot(c,tx,ty,4,'#18242c');dot(c,tx,ty,1.7,color)
   car(c,px,py,z,r[5],color)
  }else{
   const gap=r[4+j],px=X(-gap),lx=X(0)
   car(c,lx+.85*z,0,z,0,'#dce6ed')
   car(c,px-3.6*z,0,z,0,color)
   if(j)car(c,X(-r[4])-3.6*z,0,z,0,A,true)
   const gy=1.45*z
   stroke(c,[[px,gy-5],[px,gy],[lx,gy],[lx,gy-5]],color,1.5)
  }
  const title=real?(j?'B   IDM':'A   Observed'):(j?'B':'A')+'   '+sets[j].lookahead_m+' m ahead'
  const value=real?F(r[4+j])+' m':F(r[3])+' cm'
  const ty=-half/2+10
  c.fillStyle='#171b1add';c.fillRect(0,ty,120,25);c.fillStyle=color;c.fillRect(0,ty,4,25)
  text(c,title,12,ty+17,'#ffffff',13)
  c.fillStyle='#171b1ae6';c.fillRect(w-98,ty,98,25);text(c,value,w-10,ty+17,'white',14,'right')
  c.restore()
 }
 stroke(c,[[0,half],[w,half]],'#fafaf7',5)
}

function plot(j){
 const [c,w,h]=surface('c'+j),lines=plots[j],arr=lines.flat(),band=!real&&!j
 const limit=Math.max(...arr.map(Math.abs),band?5:.1)
 const tick=Math.pow(10,Math.floor(Math.log10(limit/2)))
 const cap=2*Math.ceil(limit/2/tick)*tick
 const top=real?Math.ceil(Math.max(...arr)/tick)*tick:cap,bottom=real?Math.floor(Math.min(...arr)/tick)*tick:-cap
 const X=i=>43+i/end*(w-66),Y=v=>12+(top-v)/(top-bottom||1)*(h-42)
 if(band){c.fillStyle='#e9ede9';c.fillRect(43,Y(5),w-66,Y(-5)-Y(5))}
 for(let k=0;k<=4;k++){
  const v=bottom+(top-bottom)*k/4
  stroke(c,[[43,Y(v)],[w-23,Y(v)]],'#d6dad8')
  text(c,Number(v.toFixed(1)).toString(),37,Y(v)+4,D,11,'right');text(c,(end*step*k/4).toFixed(1)+'s',X(end*k/4),h-9,D,11,'center')
 }
 if(bottom<=0)stroke(c,[[43,Y(0)],[w-23,Y(0)]],'#99a4a2')
 for(let k=lines.length-1;k>=0;k--){
  const points=lines[k].map((v,i)=>[X(i),Y(v)]),color=[A,B,D][k]
  stroke(c,points,color+'b9',1.7,k==2?[3,5]:[])
  const past=points.slice(0,Math.floor(t)+1)
  if(!Number.isInteger(t))past.push([X(t),Y(at(lines[k]))])
  stroke(c,past,color,2,k==2?[3,5]:[])
 }
 stroke(c,[[X(t),5],[X(t),h-24]],'#26333699')
 for(let k=0;k<2;k++)dot(c,X(t),Y(at(lines[k])),4,k?B:A)
 $('read'+j).innerHTML=span('A '+F(at(lines[0])),'B '+F(at(lines[1])))
}
function draw(){
 $('time').style.setProperty('--pos',100*t/end+'%');$('time').value=t;$('now').textContent=F(t*step)+' / '+F(end*step)+' s'
 scene();plot(0);plot(1)

}
function stop(){playing=false;cancelAnimationFrame(frame);$('play').textContent='▶'}
function seek(i){stop();t=clamp(real?i:Math.round(i),0,end);draw()}
function toggle(){
 if(playing)return stop()
 if(t===end)t=0
 playing=true;$('play').textContent='Ⅱ';last=performance.now()
 let pos=t
 function tick(now){
  pos+=Math.max(0,now-last)*rate/1000/step;last=now
  const next=Math.min(end,real ? pos : Math.floor(pos))
  if(next!=t){t=next;draw()}
  if(t===end)stop();else frame=requestAnimationFrame(tick)
 }
 frame=requestAnimationFrame(tick)
}
$('play').onclick=toggle;$('reset').onclick=()=>seek(0);$('peak').onclick=()=>seek(peak)
$('rate').onclick=()=>{rate=rate===2?.25:rate*2;$('rate').textContent=rate+'×'}
$('time').oninput=e=>seek(+e.target.value)
$('controls').onclick=e=>{
 const {key,value}=e.target.dataset;if(!key)return
 const old=cfg[key];cfg[key]=+value
 if(cfg.a===cfg.b)cfg[key==='a'?'b':'a']=old
 load()
}
$('defaults').onclick=()=>{cfg={v:8,len:30,a:4,b:8,ep:0};load()}
$('lane').onclick=()=>{real=false;load()};$('road').onclick=()=>{real=true;load()}
$('help').onclick=()=>{stop();$('guide').showModal()};$('close').onclick=()=>$('guide').close()
for(const id of ['c0','c1']){
 const el=$(id)
 const move=e=>seek((e.clientX-el.getBoundingClientRect().left-43)/(el.clientWidth-66)*end)
 el.onpointerdown=e=>{el.setPointerCapture(e.pointerId);move(e)}
 el.onpointermove=e=>{if(el.hasPointerCapture(e.pointerId))move(e)}
}
window.onkeydown=e=>{
 if($('guide').open||e.target.tagName==='SELECT')return
 if(e.code==='Space' && e.target.tagName!=='BUTTON'){e.preventDefault();toggle()}
 if(e.code==='ArrowRight'||e.code==='ArrowLeft'){e.preventDefault();seek(t+(e.code==='ArrowRight'?1:-1)*.1/step)}
}
$('save').onclick=()=>{
 let rows=real?[['t_s','lead_mps','measured_mps','idm_mps','gap_m','idm_gap_m','baseline_gap_m'],...series[0]]:
 [['speed_mps','length_m','lookahead_m','t_s','x_m','y_m','error_cm','steer_deg','heading_rad','target_x_m','target_y_m'],...series.flatMap((a,i)=>a.map(row=>[cfg.v,cfg.len,sets[i].lookahead_m,...row]))]
 const a=document.createElement('a')
 a.download=(real?data.roads[cfg.ep].id:'lane-'+[cfg.v,cfg.len,cfg.a,cfg.b].join('-'))+'.csv'
 a.href=URL.createObjectURL(new Blob([rows.map(r=>r.join(',')).join('\r\n')],{type:'text/csv'}));a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000)
}
const vehicle=new Image()
function openReplay(){
 const params=new URLSearchParams(location.search)
 real=params.get('mode')==='following'
 const episode=Number(params.get('episode'))
 if(Number.isInteger(episode)&&episode>=1&&episode<=data.roads.length)cfg.ep=episode-1
 const speed=Number(params.get('speed')),length=Number(params.get('length'))
 if([6,8,12].includes(speed))cfg.v=speed
 if([24,30,42].includes(length))cfg.len=length
 load()
 if(params.get('play')==='1'&&!matchMedia('(prefers-reduced-motion: reduce)').matches){
  seek(real?0:Math.round(8/cfg.v/step))
  toggle()
 }
}
vehicle.onload=()=>{window.onresize=draw;openReplay()}
vehicle.src=$('coupe').src
$('zoom').onclick=()=>{closeup=!closeup;$('zoom').textContent=closeup?'Wide view':'Close-up';draw()}
