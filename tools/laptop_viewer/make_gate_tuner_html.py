#!/usr/bin/env python3
"""GNSS 거르기 조건 6개를 슬라이더로 바꿔 보는 HTML (노트북 시각화 전용, 브라우저에서 간이 계산).
사용: python3 make_gate_tuner_html.py <출력.html> <이름>:<make_replay_html 결과.html> [...]
- 거르기 판정은 융합기(fusion_node.cpp gate_pass) 순서를 JS로 옮긴 근사: 60초 비교 → 정지 확인 → 10초 비교 → 연속 통과 후 다시 사용.
- '간이 융합'은 VIO 이동을 더하고 쓴 GNSS 쪽으로 일정 비율 당기는 단순 계산(실제 Ceres 융합기와 다름). 실제 재생 결과 선도 같이 표시.
"""
import sys, re, json

out = sys.argv[1]
recs = []
for a in sys.argv[2:]:
    name, p = a.split(':', 1)
    D = json.loads(re.search(r'const D=(\{.*?\});\n', open(p, encoding='utf-8').read(), re.S).group(1))
    g = D['g']
    recs.append(dict(name=name, t=g['t'], e=g['e'], n=g['n'], sol=g['sol'], used=g['used'],
                     v=D['v'], f=D['f'], f0=(D['f']['t'][0] if D['f']['t'] else None)))

HTML = r'''<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>GNSS 거르기 조절</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/plotly.js/2.27.0/plotly.min.js"></script>
<style>
body{margin:0;font-family:system-ui,'Noto Sans KR',sans-serif;background:#f6f7f9;color:#1d2330}
.top{display:flex;flex-wrap:wrap;gap:10px 18px;align-items:center;padding:10px 16px;background:#fff;border-bottom:1px solid #dde2e8;position:sticky;top:0;z-index:5}
.sl{display:grid;grid-template-columns:repeat(auto-fill,minmax(300px,1fr));gap:8px 18px;padding:10px 16px;background:#fff;border-bottom:1px solid #dde2e8}
.sl label{display:flex;flex-direction:column;font-size:13px}.sl .row{display:flex;align-items:center;gap:8px}.sl input[type=range]{flex:1}
.sl b{min-width:70px;text-align:right;color:#6a3fd6}.sl .h{color:#6b7380;font-size:11.5px}
.wrap{display:grid;grid-template-columns:minmax(0,3fr) minmax(0,2fr);gap:12px;padding:12px 16px}@media(max-width:900px){.wrap{grid-template-columns:minmax(0,1fr)}}
.card{background:#fff;border:1px solid #dde2e8;border-radius:10px;padding:8px}
table{border-collapse:collapse;width:100%;font-size:13px}td,th{border-bottom:1px solid #eef0f3;padding:4px 6px;text-align:left}
.note{font-size:12px;color:#6b7380;line-height:1.5}button{font:inherit;padding:3px 10px;border-radius:7px;border:1px solid #ccd;background:#fff;cursor:pointer}
</style></head><body>
<div class="top"><b>GNSS 거르기 조절</b><label>녹화 <select id="rec"></select></label>
<label><input type="checkbox" id="showreal" checked> 실제 재생 융합(점선)</label>
<button id="reset">현재 규칙값으로</button><span class="note">슬라이더를 움직이면 바로 다시 계산 · 보라 = 쓰는 GNSS · 다른 색 = 거른 이유</span></div>
<div class="sl" id="sliders"></div>
<div class="wrap"><div class="card"><div id="map" style="height:600px"></div></div>
<div class="card"><table id="sum"></table><div class="note" style="margin-top:8px">
• 거르기 판정은 융합기 코드 순서를 그대로 옮긴 계산입니다(60초 비교 → 정지 확인 → 10초 비교 → 연속 통과 후 다시 사용, GNSS 3초 넘게 끊기면 기록 비우고 막음).<br>
• <b>초록 실선 = 간이 융합</b>: VIO 이동을 더하고, 쓰는 GNSS 쪽으로 ‘당기는 세기’만큼 당기는 단순 계산입니다. 실제 융합기(창 최적화)와 다르므로 경향만 보세요. <b>초록 점선 = 실제 재생 결과</b>(그때 규칙).<br>
• VIO(빨강)는 실제 재생 첫 출력 뒤 60초에 맞춰 놓은 것이라 방향은 고정입니다.</div></div></div>
<div class="card" style="margin:0 16px 16px"><div id="strip" style="height:230px"></div></div>
<script>
const R=__DATA__;
const SL=[
 ['short','10초 이동 비교 기준 (m)',0.2,8,0.1,1.0,'10초 동안 GNSS 이동과 VIO 이동이 이보다 다르면 거름'],
 ['longthr','60초 이동 비교 기준 (m)',1,30,0.5,4.0,'60초 동안 이동 차이가 이보다 크면 거름 · 0에 가깝게 = 엄격'],
 ['longon','60초 비교 켜기 (1=켬, 0=끔)',0,1,1,1,''],
 ['supp','끊긴 뒤 60초 비교 끄는 시간 (s)',0,300,5,120,'GNSS가 끊겼다 돌아온 뒤 이 시간 동안은 60초 비교 안 함'],
 ['clear','연속 통과 (초 ≈ 개수)',0,15,1,3,'걸렀다가 다시 쓰려면 이만큼 연속으로 10초 비교 통과'],
 ['ramp','서서히 반영 (s)',0,120,5,45,'다시 쓸 때 GNSS를 이 시간에 걸쳐 0→100% 반영 (0=바로)'],
 ['still','정지 중 GNSS 움직임 기준 (m)',0.2,10,0.1,2.0,'차가 서 있는데 GNSS가 이보다 움직이면 거름'],
 ['gain','간이 융합: 당기는 세기',0.02,1,0.02,0.2,'쓰는 GNSS 1개마다 남은 차이의 몇 %를 당길지 (계산용, 융합기 값 아님)']];
const P={};const box=document.getElementById('sliders');
SL.forEach(([k,lab,mn,mx,st,df,h])=>{P[k]=df;const L=document.createElement('label');L.innerHTML=`${lab}<span class="row"><input type="range" id="s_${k}" min="${mn}" max="${mx}" step="${st}" value="${df}"><b id="v_${k}">${df}</b></span><span class="h">${h}</span>`;box.appendChild(L);});
SL.forEach(([k])=>document.getElementById('s_'+k).addEventListener('input',e=>{P[k]=+e.target.value;document.getElementById('v_'+k).textContent=P[k];run();}));
document.getElementById('reset').onclick=()=>{SL.forEach(([k,,,,,df])=>{P[k]=df;document.getElementById('s_'+k).value=df;document.getElementById('v_'+k).textContent=df;});run();};
const sel=document.getElementById('rec');R.forEach((r,i)=>{const o=document.createElement('option');o.value=i;o.textContent=r.name;sel.appendChild(o);});
sel.onchange=run;document.getElementById('showreal').onchange=run;
const interp=(T,X,t)=>{let lo=0,hi=T.length-1;if(t<=T[0])return X[0];if(t>=T[hi])return X[hi];while(hi-lo>1){const m=(lo+hi)>>1;if(T[m]<=t)lo=m;else hi=m;}const a=(t-T[lo])/(T[hi]-T[lo]);return X[lo]+a*(X[hi]-X[lo]);};
const REASON={ok:['쓰는 GNSS','#7b1fa2'],pre:['정렬 전','#9ec5f0'],nofix:['신호 없음','#cfcfcf'],short:['10초 비교','#f28e2b'],long:['60초 비교','#d62728'],still:['정지 중 움직임','#8c564b'],wait:['연속 통과 대기','#bcbd22'],gap:['끊김 후 대기','#17becf']};
function run(){
 const r=R[+sel.value];const N=r.t.length;const vt=r.v.t,vx=r.v.x,vy=r.v.y;
 const VX=t=>interp(vt,vx,t),VY=t=>interp(vt,vy,t);
 const st=new Array(N).fill('nofix');let blocked=false,cleanSince=-1,lastFix=-1,lastGap=-1;const H=[];let unblockT=-1,rampPending=false;
 for(let i=0;i<N;i++){const t=r.t[i];if(r.sol[i]===1||r.e[i]===null)continue;
  const g=[r.e[i],r.n[i]],l=[VX(t),VY(t)];
  if(lastFix>0&&t-lastFix>3){lastGap=t;H.length=0;blocked=true;cleanSince=-1;st[i]='gap';}
  lastFix=t;let reason=null;
  // 10초 비교
  let ref=null;for(const q of H){if(t-q.t>=10)ref=q;else break;}
  let mis=NaN;if(ref&&t-ref.t<=12)mis=Math.hypot(g[0]-ref.g[0]-(l[0]-ref.l[0]),g[1]-ref.g[1]-(l[1]-ref.l[1]));
  // 60초 비교
  let lmis=NaN;const supp=P.supp>0&&lastGap>=0&&t-lastGap<P.supp;
  if(P.longon&&!supp){let lr=null;for(const q of H){if(t-q.t>=60)lr=q;else break;}if(lr&&t-lr.t<=63)lmis=Math.hypot(g[0]-lr.g[0]-(l[0]-lr.l[0]),g[1]-lr.g[1]-(l[1]-lr.l[1]));}
  // 정지 확인
  let still=NaN;{const A=H.filter(q=>t-q.t<=2),B=H.filter(q=>t-q.t>=10&&t-q.t<=12);if(A.length&&B.length){const m=(S,k,j)=>S.reduce((s,q)=>s+q[k][j],0)/S.length;
   if(Math.hypot(m(A,'l',0)-m(B,'l',0),m(A,'l',1)-m(B,'l',1))<0.3)still=Math.hypot(m(A,'g',0)-m(B,'g',0),m(A,'g',1)-m(B,'g',1));}}
  H.push({t,g,l});while(H.length&&t-H[0].t>66)H.shift();
  if(isFinite(lmis)&&lmis>P.longthr)reason='long';else if(isFinite(still)&&still>P.still)reason='still';else if(isFinite(mis)&&mis>P.short)reason='short';
  if(reason){blocked=true;cleanSince=-1;st[i]=reason;continue;}
  if(isFinite(mis)){if(cleanSince<0)cleanSince=t;if(blocked&&t-cleanSince>=P.clear){blocked=false;unblockT=t;rampPending=true;}}
  if(blocked){if(st[i]!=='gap')st[i]='wait';continue;}
  st[i]=(r.f0!==null&&t<r.f0)?'pre':'ok';
  r._ramp=r._ramp||{};r._ramp[i]=unblockT>=0&&P.ramp>0?Math.max(0,1-(t-unblockT)/P.ramp):0;r._rp=r._rp||{};r._rp[i]=rampPending;rampPending=false;}
 // 간이 융합
 const fx=[],fy=[],ft=[];const t0=r.f0!==null?r.f0:r.t[0];let x=VX(t0),y=VY(t0),pt=t0,j=0,off=[0,0];
 const ids=[...Array(N).keys()].filter(i=>st[i]==='ok');let k=0;
 for(let t=t0;t<=vt[vt.length-1];t+=0.5){x+=VX(t)-VX(pt);y+=VY(t)-VY(pt);pt=t;
  while(k<ids.length&&r.t[ids[k]]<=t){const i=ids[k];let gx=r.e[i],gy=r.n[i];
   if(r._rp&&r._rp[i])off=[gx-x,gy-y];const a=r._ramp?r._ramp[i]||0:0;gx-=a*off[0];gy-=a*off[1];
   x+=P.gain*(gx-x);y+=P.gain*(gy-y);k++;}
  ft.push(t);fx.push(x);fy.push(y);}
 // 그림
 const tr=[{type:'scattergl',mode:'lines',name:'VIO',x:vx,y:vy,line:{color:'#d32f2f',width:1.5},hoverinfo:'skip'}];
 Object.entries(REASON).forEach(([key,[lab,c]])=>{const ii=[...Array(N).keys()].filter(i=>st[i]===key&&r.e[i]!==null);if(!ii.length)return;
  tr.push({type:'scattergl',mode:'markers',name:`${lab} (${ii.length})`,x:ii.map(i=>r.e[i]),y:ii.map(i=>r.n[i]),text:ii.map(i=>`${r.t[i].toFixed(0)} s · ${lab}`),hoverinfo:'text',marker:{size:key==='ok'?6:5,color:c}});});
 if(document.getElementById('showreal').checked&&r.f.t.length)tr.push({type:'scattergl',mode:'lines',name:'실제 재생 융합',x:r.f.x,y:r.f.y,line:{color:'#2e9d4f',width:2,dash:'dot'},hoverinfo:'skip'});
 tr.push({type:'scattergl',mode:'lines',name:'간이 융합',x:fx,y:fy,line:{color:'#1b7a3a',width:3},hoverinfo:'skip'});
 Plotly.react('map',tr,{margin:{l:50,r:10,t:10,b:40},xaxis:{title:'동쪽 (m)',scaleanchor:'y'},yaxis:{title:'북쪽 (m)'},legend:{x:0,y:1,bgcolor:'rgba(255,255,255,.8)',font:{size:11}},hovermode:'closest',uirevision:sel.value});
 const rows=Object.entries(REASON).map(([key,[lab,c]])=>({type:'scattergl',mode:'markers',name:lab,x:[...Array(N).keys()].filter(i=>st[i]===key).map(i=>r.t[i]),y:[...Array(N).keys()].filter(i=>st[i]===key).map(()=>lab),marker:{symbol:'line-ns-open',size:14,color:c,line:{width:2,color:c}},hoverinfo:'x'}));
 Plotly.react('strip',rows,{margin:{l:110,r:10,t:26,b:36},title:{text:'시간대별 GNSS 판정',font:{size:13}},xaxis:{title:'시간 (s)'},yaxis:{autorange:'reversed'},showlegend:false});
 const nv=st.filter(s=>s!=='nofix').length,nu=st.filter(s=>s==='ok').length;const cnt=k=>st.filter(s=>s===k).length;
 const last=[...Array(N).keys()].filter(i=>r.e[i]!==null&&r.sol[i]!==1).pop();const ex=fx[fx.length-1]-r.e[last],ey=fy[fy.length-1]-r.n[last];
 let mj=0;for(let i=1;i<fx.length;i++){const dv=Math.hypot(fx[i]-fx[i-1]-(VX(ft[i])-VX(ft[i-1])),fy[i]-fy[i-1]-(VY(ft[i])-VY(ft[i-1])));if(dv>mj)mj=dv;}
 document.getElementById('sum').innerHTML=`<tr><th>항목</th><th>값</th></tr><tr><td>쓰는 GNSS</td><td><b>${nu}</b> / ${nv}</td></tr>`+
  ['short','long','still','wait','gap','pre'].map(k=>`<tr><td>거름 · ${REASON[k][0]}</td><td>${cnt(k)}</td></tr>`).join('')+
  `<tr><td>끝에서 간이 융합 − GNSS</td><td>${Math.hypot(ex,ey).toFixed(1)} m</td></tr><tr><td>0.5초 최대 보정 (간이)</td><td>${mj.toFixed(2)} m</td></tr>`;
}
run();
</script></body></html>'''
open(out, 'w', encoding='utf-8').write(HTML.replace('__DATA__', json.dumps(recs, ensure_ascii=False)))
print('html', out, [r['name'] for r in recs])
