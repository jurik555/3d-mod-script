"""Собирает out/viewer.html — просмотрщик моделей ножен в одном файле (без интернета).

Запуск: python knife_sheath/make_viewer.py   (после knife_sheath.py)
Управление: тянуть — вращать, колесо/щипок — масштаб, ползунок — разрез.
"""
import base64
import importlib.util
from pathlib import Path

import numpy as np
import cadquery as cq

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("ks", HERE / "knife_sheath.py")
ks = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ks)

MODELS = [("Ножны", ks.sheath()), ("Тестовый срез", ks.test_slice())]


def mesh_b64(shape):
    verts, tris = shape.val().tessellate(0.03, 0.2)
    v = np.array([(p.x, p.y, p.z) for p in verts], dtype=np.float64)
    t = np.array(tris, dtype=np.int64)
    q = np.round(v[t].reshape(-1, 3) * 100).astype("<i2")  # 0.01 мм
    return base64.b64encode(q.tobytes()).decode(), len(t)


items = []
for name, shp in MODELS:
    b, n = mesh_b64(shp)
    print(f"{name}: {n} треугольников")
    items.append(f'{{name:"{name}",data:"{b}"}}')

HTML = r"""<!DOCTYPE html>
<html lang="ru"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Ножны — просмотр</title>
<style>
html,body{margin:0;height:100%;background:#1e2227;color:#ddd;font:14px system-ui,sans-serif;overflow:hidden}
canvas{display:block;width:100%;height:100%;touch-action:none}
#ui{position:absolute;left:8px;top:8px;right:8px;display:flex;flex-wrap:wrap;gap:6px;align-items:center}
button{background:#333a42;color:#ddd;border:1px solid #556;border-radius:6px;padding:6px 10px;font-size:14px}
button.on{background:#3d6fa8;color:#fff}
label{background:#333a42cc;border-radius:6px;padding:4px 8px;display:flex;gap:6px;align-items:center}
#info{position:absolute;left:8px;bottom:8px;font-size:12px;opacity:.75}
</style></head><body>
<canvas id="c"></canvas>
<div id="ui">
 <span id="models"></span>
 <label>Разрез <select id="axis"><option value="-1">нет</option><option value="1">по толщине</option><option value="0">по ширине</option></select></label>
 <label><input id="cut" type="range" min="0" max="1000" value="500" style="width:140px"></label>
 <button id="reset">Вид</button>
</div>
<div id="info"></div>
<script>
const MODELS=[__ITEMS__];
const cv=document.getElementById('c'),gl=cv.getContext('webgl',{antialias:true});
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o}
const pr=gl.createProgram();
gl.attachShader(pr,sh(gl.VERTEX_SHADER,`attribute vec3 p,n;uniform mat4 M,P;varying vec3 vn,vp;
void main(){vp=p;vn=mat3(M)*n;gl_Position=P*M*vec4(p,1.);}`));
gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,`precision mediump float;varying vec3 vn,vp;uniform vec4 C;
void main(){if(C.w>.5){float v=C.x>.5?vp.y:vp.x;if(v<C.y)discard;}
 if(!gl_FrontFacing){gl_FragColor=vec4(.85,.35,.25,1.);return;}
 vec3 N=normalize(vn);float d=max(dot(N,normalize(vec3(.4,.6,1.))),0.);float r=max(dot(N,normalize(vec3(-.6,-.3,.5))),0.);
 gl_FragColor=vec4(vec3(.32,.55,.8)*(.28+.62*d+.2*r),1.);}`));
gl.linkProgram(pr);gl.useProgram(pr);
const L={p:gl.getAttribLocation(pr,'p'),n:gl.getAttribLocation(pr,'n'),M:gl.getUniformLocation(pr,'M'),P:gl.getUniformLocation(pr,'P'),C:gl.getUniformLocation(pr,'C')};
function load(m){if(m.buf)return;const b=atob(m.data),u=new Uint8Array(b.length);for(let i=0;i<b.length;i++)u[i]=b.charCodeAt(i);
 const q=new Int16Array(u.buffer),N=q.length,P=new Float32Array(N),Nn=new Float32Array(N);const mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9];
 for(let i=0;i<N;i++){P[i]=q[i]/100;const a=i%3;mn[a]=Math.min(mn[a],P[i]);mx[a]=Math.max(mx[a],P[i]);}
 for(let i=0;i<N;i+=9){const ax=P[i+3]-P[i],ay=P[i+4]-P[i+1],az=P[i+5]-P[i+2],bx=P[i+6]-P[i],by=P[i+7]-P[i+1],bz=P[i+8]-P[i+2];
  let x=ay*bz-az*by,y=az*bx-ax*bz,z=ax*by-ay*bx;const l=Math.hypot(x,y,z)||1;for(let k=0;k<9;k+=3){Nn[i+k]=x/l;Nn[i+k+1]=y/l;Nn[i+k+2]=z/l;}}
 m.buf=[gl.createBuffer(),gl.createBuffer()];gl.bindBuffer(gl.ARRAY_BUFFER,m.buf[0]);gl.bufferData(gl.ARRAY_BUFFER,P,gl.STATIC_DRAW);
 gl.bindBuffer(gl.ARRAY_BUFFER,m.buf[1]);gl.bufferData(gl.ARRAY_BUFFER,Nn,gl.STATIC_DRAW);m.n=N/3;m.mn=mn;m.mx=mx;
 m.c=[0,1,2].map(a=>(mn[a]+mx[a])/2);m.r=Math.hypot(mx[0]-mn[0],mx[1]-mn[1],mx[2]-mn[2])/2;delete m.data;}
let cur=0,rx=-1.2,rz=0.6,dist=3;
const box=document.getElementById('models');
MODELS.forEach((m,i)=>{const b=document.createElement('button');b.textContent=m.name;b.onclick=()=>sel(i);box.appendChild(b);m.btn=b;});
function sel(i){cur=i;load(MODELS[i]);MODELS.forEach((m,j)=>m.btn.classList.toggle('on',i==j));const m=MODELS[i];
 document.getElementById('info').textContent=`${(m.mx[0]-m.mn[0]).toFixed(1)} × ${(m.mx[1]-m.mn[1]).toFixed(1)} × ${(m.mx[2]-m.mn[2]).toFixed(1)} мм`;draw();}
function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k];o[i*4+j]=s;}return o}
function draw(){const m=MODELS[cur],w=cv.clientWidth*devicePixelRatio,h=cv.clientHeight*devicePixelRatio;if(cv.width!=w||cv.height!=h){cv.width=w;cv.height=h;}
 gl.viewport(0,0,w,h);gl.clearColor(.12,.13,.15,1);gl.clear(16640);gl.enable(gl.DEPTH_TEST);
 const s=1/m.r,cx=Math.cos(rx),sx=Math.sin(rx),cz=Math.cos(rz),sz=Math.sin(rz);
 const T=[s,0,0,0,0,s,0,0,0,0,s,0,-m.c[0]*s,-m.c[1]*s,-m.c[2]*s,1];
 const Rz=[cz,sz,0,0,-sz,cz,0,0,0,0,1,0,0,0,0,1],Rx=[1,0,0,0,0,cx,sx,0,0,-sx,cx,0,0,0,0,1],Tz=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,-dist,1];
 const M=mul(Tz,mul(Rx,mul(Rz,T)));const a=w/h,f=1/Math.tan(.35),n=.1,F=50;
 const P=[f/a,0,0,0,0,f,0,0,0,0,(F+n)/(n-F),-1,0,0,2*F*n/(n-F),0];
 gl.uniformMatrix4fv(L.M,false,M);gl.uniformMatrix4fv(L.P,false,new Float32Array(P));
 const ax=+document.getElementById('axis').value,t=document.getElementById('cut').value/1000;
 const lim=ax<0?0:m.mn[ax]+(m.mx[ax]-m.mn[ax])*t;gl.uniform4f(L.C,ax==1?1:0,lim,0,ax<0?0:1);
 gl.bindBuffer(gl.ARRAY_BUFFER,m.buf[0]);gl.enableVertexAttribArray(L.p);gl.vertexAttribPointer(L.p,3,gl.FLOAT,false,0,0);
 gl.bindBuffer(gl.ARRAY_BUFFER,m.buf[1]);gl.enableVertexAttribArray(L.n);gl.vertexAttribPointer(L.n,3,gl.FLOAT,false,0,0);
 gl.drawArrays(gl.TRIANGLES,0,m.n);}
const pts=new Map();let pd=0;
cv.onpointerdown=e=>{cv.setPointerCapture(e.pointerId);pts.set(e.pointerId,[e.clientX,e.clientY]);};
cv.onpointerup=cv.onpointercancel=e=>{pts.delete(e.pointerId);pd=0;};
cv.onpointermove=e=>{if(!pts.has(e.pointerId))return;const o=pts.get(e.pointerId);pts.set(e.pointerId,[e.clientX,e.clientY]);
 if(pts.size==1){rz+=(e.clientX-o[0])*.01;rx+=(e.clientY-o[1])*.01;}else{const v=[...pts.values()],d=Math.hypot(v[0][0]-v[1][0],v[0][1]-v[1][1]);if(pd)dist=Math.min(10,Math.max(.8,dist*pd/d));pd=d;}draw();};
cv.onwheel=e=>{e.preventDefault();dist=Math.min(10,Math.max(.8,dist*Math.exp(e.deltaY*.001)));draw();};
document.getElementById('axis').onchange=draw;document.getElementById('cut').oninput=draw;
document.getElementById('reset').onclick=()=>{rx=-1.2;rz=.6;dist=3;draw();};
addEventListener('resize',draw);sel(0);
</script></body></html>
"""

out = HERE / "out" / "viewer.html"
out.write_text(HTML.replace("__ITEMS__", ",".join(items)), encoding="utf-8")
print(out, f"{out.stat().st_size / 1e6:.1f} МБ")
