"""Эскизы корпуса v5 (только форма, не для печати).
Запуск: python concept.py A|B|C папка [качество] [front,rear,side,top,xray]
Печатает запас от макетов электроники до наружной поверхности.
"""
import bpy, bmesh, sys, math, numpy as np
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
V=sys.argv[1]; OUT=sys.argv[2]; Q=int(sys.argv[3]) if len(sys.argv)>3 else 32
bpy.ops.wm.read_factory_settings(use_empty=True); sc=bpy.context.scene
def mat(n,c,r=.45,m=0,coat=0,em=0):
    x=bpy.data.materials.new(n); x.use_nodes=True; b=x.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value=(*c,1); b.inputs['Roughness'].default_value=r; b.inputs['Metallic'].default_value=m; b.inputs['Coat Weight'].default_value=coat
    if em: b.inputs['Emission Color'].default_value=(*c,1); b.inputs['Emission Strength'].default_value=em
    return x
M=dict(graph=mat('g',(.075,.08,.088),.5),dark=mat('d',(.014,.015,.017),.5),light=mat('l',(.56,.58,.6),.42),orange=mat('o',(.85,.13,.01),.38,coat=.2),
  carbon=mat('c',(.02,.02,.022),.3,coat=.4),metal=mat('m',(.3,.3,.32),.35,.9),glass=mat('gl',(.008,.01,.016),.06,coat=1),green=mat('gr',(.05,1,.25),em=4),red=mat('r',(1,.05,.03),em=4),
  bat=mat('b',(.1,.3,.8)),esc=mat('e',(.9,.6,.05)),pcb=mat('p',(.05,.5,.25)))
def obj(n,vs,fs,m):
    me=bpy.data.meshes.new(n); me.from_pydata([tuple(v) for v in vs],[],fs)
    bm=bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm,verts=bm.verts,dist=1e-4); bmesh.ops.recalc_face_normals(bm,faces=bm.faces); bm.to_mesh(me); bm.free()
    me.materials.append(M[m]); o=bpy.data.objects.new(n,me); sc.collection.objects.link(o); return o
def apply(o):
    dg=bpy.context.evaluated_depsgraph_get(); me=bpy.data.meshes.new_from_object(o.evaluated_get(dg)); o.modifiers.clear(); o.data=me; return o
def bevel(o,w=2.0,seg=3,ang=12):
    b=o.modifiers.new('b','BEVEL'); b.width=w; b.segments=seg; b.limit_method='ANGLE'; b.angle_limit=math.radians(ang); b.use_clamp_overlap=True
    apply(o); o.data.shade_smooth(); o.data.set_sharp_from_angle(angle=math.radians(30)); return o
def boo(o,t,op='DIFFERENCE',keep=False):
    b=o.modifiers.new('x','BOOLEAN'); b.object=t; b.operation=op; b.solver='FLOAT' if len(o.data.vertices)>20000 else 'EXACT'; bpy.context.view_layer.update(); apply(o)
    if not keep: bpy.data.objects.remove(t)
    return o
def loft(n,secs,m,axis=None):
    """secs: (x,[(y,z)...]) половина профиля от верха к низу; зеркалится"""
    vs=[];k=None
    for x,h in secs:
        r=[(y,z) for y,z in h]+[(-y,z) for y,z in reversed(h)]
        k=len(r); vs+=[(x,y,z) for y,z in r]
    fs=[[i*k+j,i*k+(j+1)%k,(i+1)*k+(j+1)%k,(i+1)*k+j] for i in range(len(secs)-1) for j in range(k)]
    fs+=[list(range(k)),list(range((len(secs)-1)*k,len(secs)*k))]
    return obj(n,vs,fs,m)
def box(n,c,s,m,b=0,rot=None):
    vs=[Vector((x*s[0]/2,y*s[1]/2,z*s[2]/2)) for x in(-1,1) for y in(-1,1) for z in(-1,1)]
    if rot: R=Matrix.Rotation(math.radians(rot[1]),3,rot[0]); vs=[R@v for v in vs]
    o=obj(n,[v+Vector(c) for v in vs],[(0,1,3,2),(4,6,7,5),(0,4,5,1),(2,3,7,6),(0,2,6,4),(1,5,7,3)],m)
    return bevel(o,b) if b else o
def cyl(n,p,q,r,m,r2=None,k=48,b=0):
    p,q=Vector(p),Vector(q); r2=r if r2 is None else r2; R=(q-p).to_track_quat('Z','Y').to_matrix(); vs=[]
    for c,rr in((p,r),(q,r2)): vs+=[c+R@Vector((rr*math.cos(2*math.pi*i/k),rr*math.sin(2*math.pi*i/k),0)) for i in range(k)]
    o=obj(n,vs,[[i,(i+1)%k,k+(i+1)%k,k+i] for i in range(k)]+[list(range(k)),list(range(k,2*k))],m)
    if b: bevel(o,b,3,40)
    else: o.data.shade_smooth(); o.data.set_sharp_from_angle(angle=.6)
    return o
def arm(o,a): o.data.transform(Matrix.Rotation(math.radians(a),4,'Z')); o.data.update(); return o
def armloft(n,secs,m,a,b=1.5):
    """secs: (r, полуширина верх, полуширина, низ полуш., zверх, zсер, zниз)"""
    return arm(bevel(loft(n,[(r,[(0,zt),(wt,zt),(w,zm),(wb,zb),(0,zb)]) for r,wt,w,wb,zt,zm,zb in secs],m),b),a)
A=(45,135,225,315); MR=225; TZ=-10.5; ZP=48
# ---------- внутренности (одинаковые для всех) ----------
INN={}
def inner(n,c,s,m): INN[n]=box('in_'+n,c,s,m)
inner('battery',(-30,0,-43),(140,45,40),'bat')
for i,(x,s) in enumerate(((9,1),(9,-1),(-73,1),(-73,-1))): inner(f'esc{i}',(x,s*31,-43),(73,12,28),'esc')
inner('damper',(0,0,16),(100,70,15),'dark'); inner('pixhawk',(0,0,31.7),(81.5,50,15.5),'pcb')
inner('pdb',(75,14,12.5),(36,36,5),'pcb'); inner('power',(72,-20,9.5),(25,21,9),'esc')
inner('orangepi',(-73,0,17.8),(32,65,15.6),'pcb'); inner('receiver',(-104,0,12.5),(26.2,47,15),'pcb')
inner('deck',(-8,0,2.5),(205,70,5),'light')
for a in A:
    t=cyl('tube',(36,0,TZ),(211,0,TZ),8,'carbon'); arm(t,a)
# ---------- корпуса ----------
ACC='orange'
def prof(zt,wt,wm,zm,zm2,wb,zb): return [(0,zt),(wt,zt),(wm,zm),(wm,zm2),(wb,zb),(0,zb)]
def vents(o,x,y,z,n,dx,L,h,ry=0,depth=8):
    vs=[];fs=[]
    for i in range(n):
        for s in(1,-1):
            b=box('v',(x+i*dx,s*y,z),(L,depth,h),'dark',rot=('Y',ry)); k=len(vs); vs+=[v.co.copy() for v in b.data.vertices]; fs+=[[k+q for q in p.vertices] for p in b.data.polygons]; bpy.data.objects.remove(b)
    boo(o,obj('v',vs,fs,'dark'))
def motors(pod,ring,legm,style):
    for i,a in enumerate(A):
        if style=='facet':
            k=8; armloft('sleeve',[(166,9,12,9,0,TZ,-21),(206,13,17,13,2,TZ,-23)],pod,a)
            o=cyl('pod',(MR,0,-22),(MR,0,12),23,pod,20,k=8); o.data.transform(Matrix.Translation((MR,0,0))@Matrix.Rotation(math.pi/8,4,'Z')@Matrix.Translation((-MR,0,0))); arm(bevel(o,2),a)
            leg=[(-20,15,11),(-50,10.5,7.5),(-90,6,4.5)]
            vs=[];
            for z,l,w in leg:
                off=(-20-z)*.16
                vs+=[(MR+off+x*l,y*w,z) for x,y in((1,.45),(.45,1),(-.45,1),(-1,.45),(-1,-.45),(-.45,-1),(.45,-1),(1,-.45))]
            fs=[[j*8+q,j*8+(q+1)%8,(j+1)*8+(q+1)%8,(j+1)*8+q] for j in range(2) for q in range(8)]+[list(range(8)),list(range(16,24))]
            arm(bevel(obj('leg',vs,fs,legm),1.5),a)
        else:
            if style=='tube':
                arm(cyl('sleeve',(172,0,TZ),(214,0,TZ),12.5,pod,14,b=2),a)
            arm(cyl('pod',(MR,0,-22),(MR,0,12),21,pod,19,b=4),a)
            arm(cyl('leg',(MR,0,-20),(MR+(10 if style=='mono' else 14),0,-90),13 if style=='mono' else 9,legm,6 if style=='mono' else 6,b=2),a)
        arm(cyl('ring',(MR,0,12),(MR,0,14.5),18.5,ring),a)
        arm(cyl('motor',(MR,0,14.5),(MR,0,42),14,'metal',b=2),a); arm(cyl('hub',(MR,0,42),(MR,0,54),8,'dark',b=1.5),a)
        c=Matrix.Rotation(math.radians(a),3,'Z')@Vector((MR,0,0))
        # винт
        N=14; tw=20+67*i
        for h in(0,180):
            up=[];
            for j in range(N+1):
                u=j/N; r=6+u*121; w=(7+22*math.sin(math.pi*min(1,u**.6))**.8*(1-u*.35)) if u<1 else 5; tt=math.radians(24*(1-u)+7)
                for s in(-.35,.65): up.append((r,s*w,ZP+s*w*math.sin(tt)*.6))
            vs=up+[(x,y,z+1.3) for x,y,z in up]; k=len(up); fs=[]
            for j in range(N):
                p=2*j; fs+=[(p,p+1,p+3,p+2),(k+p,k+p+2,k+p+3,k+p+1),(p,p+2,k+p+2,k+p),(p+1,k+p+1,k+p+3,p+3)]
            fs+=[(0,k,k+1,1),(2*N,2*N+1,k+2*N+1,k+2*N)]
            o=obj('prop',vs,fs,'dark'); o.data.materials.append(M[ACC])
            for p in o.data.polygons:
                if p.center.x>112: p.material_index=1
            o.data.transform(Matrix.Translation(c)@Matrix.Rotation(math.radians(tw+h),4,'Z')); o.data.shade_smooth(); o.data.set_sharp_from_angle(angle=.5)
        # навигационный огонь
        arm(box('nav',(MR+21.5,0,0),(3,12,5),'green' if a in(225,315) else 'red',1),a)
def gimbal(x=87):
    cyl('gm',(x,0,-5),(x,0,-17),20,'dark',b=2); box('ga',(x-10,-24,-35),(13,7,40),'graph',2)
    cyl('gx',(x-6,-29,-49),(x-6,-19,-49),14,'graph',b=2)
    box('gc',(x+1,2,-50),(46,38,38),'graph',6); cyl('gl',(x+22,2,-50),(x+27,2,-50),14,'dark',b=1); cyl('gg',(x+26,2,-50),(x+27.6,2,-50),11,'glass')
def gps(x,z,m='graph',r=26): cyl('gps',(x,0,z),(x,0,z+13),r,m,r-3,b=3)
def eyes(x,y,z,r=5.5):
    for s in(1,-1): cyl('eye',(x-6,s*y,z),(x,s*y,z),r+2,'dark',b=.8); cyl('eg',(x-1,s*y,z),(x+.7,s*y,z),r,'glass')
hulls=[]
if V=='A':   # гранёный
    up=[(122,prof(17,13,25,6,-1,21,-5)),(100,prof(31,20,40,9,-2,34,-6)),(56,prof(44,27,44,17,-4,40,-22)),(-52,prof(45,28,44,17,-4,40,-22)),(-96,prof(37,25,41,13,-4,38,-22)),(-140,prof(23,17,30,9,-2,24,-17))]
    lo=[(53,prof(-20,37,41.5,-24,-55,30,-66)),(44,prof(-20,38,42,-24,-56,31,-69)),(-108,prof(-20,38,42,-24,-56,31,-69)),(-130,prof(-20,30,36,-24,-46,26,-56))]
    U=bevel(loft('upper',up,'graph'),2.2); L=bevel(loft('lower',lo,'dark'),2.2)
    for a in A: hulls.append(armloft('shoulder',[(40,15,20,16,7,-8,-23),(78,14,19,15,6,-8,-23),(104,9.5,12.5,10,-.5,TZ,-20.5)],'graph',a))
    hulls+=[U,L]
    # капот с акцентом
    hood=bevel(loft('hood',[(80,[(0,40),(9,40),(9,36),(0,36)]),(52,[(0,47),(20,47),(20,42),(0,42)]),(-46,[(0,48),(21,48),(21,42),(0,42)])],'dark'),1)
    for s in(1,-1): box('stripe',(3,s*24.6,45.6),(94,2.6,1.6),'orange',.6)
    vents(U,-46,43,5,4,-11,5,15,28); vents(L,34,42,-40,4,-9,4,17,28); vents(L,-104,42,-40,3,-9,4,17,28)
    box('visor',(116.5,0,7),(12,44,9),'glass',3,rot=('Y',10)); eyes(122.6,14,6.5,4)
    gps(-86,37,'dark',25); motors('graph','orange','dark','facet')
    for s in(1,-1): box('latch',(-20,s*42.5,-27),(26,3,7),'orange',1)
if V=='B':   # монокок
    def se(x,w,zt,zb,n=2.6,k=14):
        c=(zt+zb)/2; h=(zt-zb)/2; r=[]
        for i in range(k+1):
            t=math.pi/2-math.pi*i/k; r.append((w*abs(math.cos(t))**(2/n),c+h*math.copysign(abs(math.sin(t))**(2/n),math.sin(t))))
        r[0]=(0,zt); r[-1]=(0,zb); return x,r
    U=loft('upper',[se(126,22,16,-3),se(116,33,25,-6),se(92,41,36,-9),se(56,45,46,-24),se(0,45,49,-25),se(-52,44,48,-25),se(-100,40,39,-24),se(-138,30,27,-20),se(-150,21,20,-13)],'light')
    for a in A:
        s=loft('sh',[(28,se(0,23,14,-24)[1]),(80,se(0,20,8,-23)[1]),(120,se(0,14.5,2.5,-21.5)[1]),(170,se(0,12.5,2,-22)[1]),(216,se(0,15,4,-22)[1])],'light'); boo(U,arm(s,a),'UNION')
        boo(U,arm(cyl('pd',(MR,0,-22),(MR,0,12),20.5,'light',19),a),'UNION')
    r=U.modifiers.new('r','REMESH'); r.mode='VOXEL'; r.voxel_size=2.0; apply(U)
    s=U.modifiers.new('s','CORRECTIVE_SMOOTH') if 0 else U.modifiers.new('s','SMOOTH'); s.factor=.5; s.iterations=14; apply(U); U.data.shade_smooth()
    L=bevel(loft('lower',[(55,prof(-19,36,41,-24,-54,31,-66)),(44,prof(-19,38,42,-24,-56,33,-69)),(-108,prof(-19,38,42,-24,-56,33,-69)),(-134,prof(-19,28,35,-24,-44,26,-53))],'graph'),5,5)
    hulls=[U,L]
    vents(U,-58,45,8,4,-10,4.5,16,30,12); vents(L,36,42,-40,4,-9,4,17,30)
    vis=loft('visor',[(60,[(0,60),(11,60),(11,30),(0,30)]),(100,[(0,60),(27,60),(27,20),(0,20)]),(135,[(0,60),(30,60),(30,5),(0,5)])],'glass')
    # маска: чуть раздутая копия корпуса, обрезанная
    k=U.copy(); k.data=U.data.copy(); sc.collection.objects.link(k); k.name='mask'
    for v in k.data.vertices: v.co+=v.normal*.7
    boo(k,vis,'INTERSECT'); k.data.materials.clear(); k.data.materials.append(M['glass']); [setattr(p,'material_index',0) for p in k.data.polygons]
    k.data.shade_smooth()
    gps(-88,41,'graph',25)
    for a in A: arm(cyl('band',(150,0,TZ+.4),(156,0,TZ+.4),13.6,'orange',b=.8),a)
    motors('light','graph','graph','mono')
if V=='C':   # спасательный модуль с ручкой
    up=[(116,prof(20,24,34,12,0,30,-5)),(98,prof(34,30,42,24,-2,38,-7)),(54,prof(42,36,45,30,-4,42,-22)),(-60,prof(42,36,45,30,-4,42,-22)),(-128,prof(36,32,42,26,-4,38,-22)),(-138,prof(28,28,36,20,-4,32,-18))]
    lo=[(52,prof(-20,38,43,-24,-60,36,-69)),(-112,prof(-20,38,43,-24,-60,36,-69)),(-128,prof(-20,34,38,-24,-54,32,-62))]
    U=bevel(loft('upper',up,'orange'),4,4); L=bevel(loft('lower',lo,'dark'),3,4); hulls=[U,L]
    for a in A: hulls.append(armloft('shoulder',[(38,18,21,19,6,-6,-23),(84,17,20,18,5,-6,-23),(92,13,16,14,2,-6,-21)],'dark',a,2.5)); arm(cyl('nut',(90,0,TZ),(108,0,TZ),12.5,'graph',11.5,k=12,b=1.5),a)
    # рёбра модуля батареи
    for x in range(-100,40,14):
        if abs(x+30)<18: continue
        for s in(1,-1): box('rib',(x,s*43.3,-43),(5,3,30),'graph',1)
    for s in(1,-1): box('latch',(-30,s*44,-42),(24,4,22),'orange',1.5); box('latch2',(-30,s*46,-46),(16,2,5),'dark',.6)
    # ручка-дуга, GPS на перемычке
    P=[(58,36),(34,68),(-78,68),(-108,32)]
    for s in(1,-1):
        for p,q in zip(P,P[1:]): cyl('bar',(p[0],s*28,p[1]),(q[0],s*28,q[1]),5,'dark')
        for p in P[1:3]: 
            bpy.ops.mesh.primitive_uv_sphere_add(radius=5,location=(p[0],s*28,p[1])); o=bpy.context.object; o.data.materials.append(M['dark']); o.data.shade_smooth(); o.name='bar'
        for x in(58,-108): cyl('foot',(x,s*28,33 if x<0 else 34),(x,s*28,43 if x>0 else 39),8.5,'dark',b=1.5)
    cyl('grip',(34,-28,68),(34,28,68),6.2,'graph'); box('bridge',(-62,0,68),(34,56,7),'dark',2); gps(-62,70,'dark',26)
    vents(U,-46,45,13,5,-10,4.5,17,0); vents(U,60,45,13,0,1,1,1)
    box('face',(112,0,6),(12,58,13),'dark',3); eyes(119,18,6,5)
    for s in(1,-1): box('lamp',(118,s*4.5,6),(2,7,6),'light',.6)
    motors('dark','orange','dark','tube')
gimbal()
# ---------- проверка: внутренности внутри объединения оболочек ----------
bpy.context.view_layer.update()
T=[]
for h in hulls:
    bm=bmesh.new(); bm.from_mesh(h.data); T.append(BVHTree.FromBMesh(bm)); bm.free()
def dist(p):  # знаковое расстояние до ближайшей оболочки, + внутри
    best=-99
    for t in T:
        votes=0
        for d in(Vector((.123,.456,.881)),Vector((-.61,.33,.72)),Vector((.41,-.77,-.49))):
            n=0; q=p.copy(); d=d.normalized()
            for _ in range(60):
                h=t.ray_cast(q,d)
                if h[0] is None: break
                n+=1; q=h[0]+d*1e-3
            votes+=n%2
        r=t.find_nearest(p)[3]; best=max(best,r if votes>1 else -r)
    return best
for n,o in INN.items():
    b=[Vector(c) for c in o.bound_box]; lo=Vector(map(min,*b)); hi=Vector(map(max,*b)); g=[]
    for i in np.linspace(0,1,7):
        for y in(0,.5,1):
            for z in(0,.5,1): g.append(Vector((lo.x+(hi.x-lo.x)*i,lo.y+(hi.y-lo.y)*y,lo.z+(hi.z-lo.z)*z)))
    d,p=min(((dist(q),q) for q in g),key=lambda t:t[0]); print(f'{V} {n}: запас {d:.1f} мм в {tuple(round(c) for c in p)}')
pts=[v.co for h in hulls for v in h.data.vertices if v.co.xy.length<150]
print(V,'габарит корпуса без лучей: длина %.0f'%(max(p.x for p in pts)-min(p.x for p in pts)),'ширина в центре %.0f'%(2*max(abs(v.co.y) for h in hulls if h.name.startswith('lower') for v in h.data.vertices)),'высота %.0f'%(max(p.z for p in pts)-min(p.z for p in pts)))
cl=min((math.hypot(max(0,math.hypot(abs(p.x)-159.1,abs(p.y)-159.1)-127),ZP-2-p.z) for p in pts)); print(V,'зазор до винта %.1f'%cl)
# ---------- студия ----------
w=bpy.data.worlds.new('w'); sc.world=w; w.use_nodes=True; w.node_tree.nodes['Background'].inputs[0].default_value=(.75,.8,.86,1); w.node_tree.nodes['Background'].inputs[1].default_value=.55
fl=mat('floor',(.42,.44,.46),.6); M['floor']=fl; obj('floor',[(-6000,-6000,-90.5),(6000,-6000,-90.5),(6000,6000,-90.5),(-6000,6000,-90.5)],[(0,1,2,3)],'floor')
for loc,s,p in(((450,-650,900),420,5.5e6),((800,600,350),500,1.8e6),((-800,300,650),350,5e6)):
    l=bpy.data.lights.new('l','AREA'); l.size=s; l.energy=p; o=bpy.data.objects.new('l',l); o.location=loc; o.rotation_euler=(-Vector(loc)).to_track_quat('-Z','Y').to_euler(); sc.collection.objects.link(o)
cam=bpy.data.objects.new('cam',bpy.data.cameras.new('cam')); sc.collection.objects.link(cam); sc.camera=cam; cam.data.clip_end=20000
sc.render.engine='CYCLES'; sc.cycles.samples=Q; sc.cycles.use_denoising=True; sc.view_settings.view_transform='AgX'; sc.view_settings.look='AgX - Medium High Contrast'; sc.view_settings.exposure=.35
if '--fit' in sys.argv: sys.exit()
def shot(n,loc,t,lens,W=1500,H=1000):
    cam.location=loc; cam.rotation_euler=(Vector(t)-Vector(loc)).to_track_quat('-Z','Y').to_euler(); cam.data.lens=lens
    sc.render.resolution_x=W; sc.render.resolution_y=H; sc.render.filepath=f'{OUT}/{V}_{n}.png'; bpy.ops.render.render(write_still=True)
for o in INN.values(): o.hide_render=True
S=sys.argv[4].split(',') if len(sys.argv)>4 else ['front','rear','side','top','xray']
if 'front' in S: shot('front',(760,-520,260),(0,0,-22),58)
if 'rear' in S: shot('rear',(-680,-560,380),(0,0,-22),58)
if 'side' in S: shot('side',(0,-1100,20),(0,0,-15),76,1500,560)
if 'top' in S: shot('top',(.1,0,1250),(0,0,0),70,1300,1300)
if 'xray' in S:
    for o in INN.values(): o.hide_render=False
    for h in bpy.data.objects:
        if h.type=='MESH' and h.name.split('.')[0] in('upper','shoulder','hood','stripe','mask','lower','rib','latch','latch2','prop','bar','grip','bridge','foot','gps','visor','face','eye','eg','lamp','visor','nut','floor','band'): h.hide_render= h.name.split('.')[0]!='floor'
    shot('xray',(420,-520,560),(-10,0,-15),70,1300,1000)
