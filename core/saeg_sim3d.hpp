#pragma once
#include <array>

#include "saeg_depth_region.hpp"

namespace saeg {

inline bool write_scene_sim(const Scene& s0,
                            const std::vector<ToolMove>& moves,
                            const char* filename) {
    (void)s0;
    if (moves.empty()) return false;
    double x0=1e18,y0=1e18,x1=-1e18,y1=-1e18,zmin=0;
    for(const auto&m:moves){x0=std::min(x0,m.x);y0=std::min(y0,m.y);
      x1=std::max(x1,m.x);y1=std::max(y1,m.y);zmin=std::min(zmin,m.z);}
    double M=10;x0-=M;y0-=M;x1+=M;y1+=M;

    struct Seg{double z,r,f;std::vector<Vec2>pts;};
    std::vector<Seg>segs;
    for(const auto&m:moves){
        if(segs.empty()||segs.back().z!=m.z||segs.back().r!=m.r){
            Seg sg;sg.z=m.z;sg.r=m.r;sg.f=m.f;sg.pts.push_back({m.x,m.y});segs.push_back(sg);}
        else segs.back().pts.push_back({m.x,m.y});}

    struct CS{std::vector<Capsule>caps;std::vector<Vec2>pts;double z,r,f,len,dur;};
    std::vector<CS>cut;double total=0;
    for(auto&sg:segs){ if(sg.pts.size()<2)continue;
        CS c;c.z=sg.z;c.r=sg.r;c.f=sg.f;c.pts=sg.pts;
        c.caps=polyline_to_capsules_extended(sg.pts,sg.r,sg.r*0.01);
        double L=0;for(std::size_t i=1;i<sg.pts.size();++i)L+=dist(sg.pts[i-1],sg.pts[i]);
        c.len=L;c.dur=L/(sg.f/60.0);total+=c.dur;cut.push_back(std::move(c));}

    std::ostringstream tl;tl.precision(4);tl<<"[";
    { double curT=0;bool ft=true;
      for(auto&c:cut){double acc=0;
        for(std::size_t i=0;i<c.pts.size();++i){
            if(i>0)acc+=dist(c.pts[i-1],c.pts[i]);
            double t=curT+acc/(c.f/60.0);
            if(!ft)tl<<",";ft=false;
            tl<<"{\"t\":"<<t<<",\"x\":"<<c.pts[i].x<<",\"y\":"<<c.pts[i].y
              <<",\"z\":"<<c.z<<",\"r\":"<<c.r<<"}";}
        curT+=c.dur;}
      tl<<"]";}

    int F=1000;
    std::ostringstream out;out.precision(4);
    out<<"{\"x0\":"<<x0<<",\"y0\":"<<y0<<",\"x1\":"<<x1<<",\"y1\":"<<y1
       <<",\"zmin\":"<<zmin<<",\"total\":"<<total<<",\"tl\":"<<tl.str()<<",\"frames\":[";

    for(int k=1;k<=F;++k){
        double T=total*k/F;
        Scene sc=create_stock_scene(x0,y0,x1,y1);
        double acc=0;
        for(auto&c:cut){
            if(acc+c.dur<=T){apply_capsules_operation(sc,c.caps,c.z);acc+=c.dur;}
            else{double d=(T-acc)/c.dur*c.len;
                std::vector<Vec2>sp;sp.push_back(c.pts[0]);double a2=0;
                for(std::size_t i=1;i<c.pts.size();++i){double sl=dist(c.pts[i-1],c.pts[i]);
                    if(a2+sl>=d){double t=(d-a2)/sl;sp.push_back({c.pts[i-1].x+(c.pts[i].x-c.pts[i-1].x)*t,c.pts[i-1].y+(c.pts[i].y-c.pts[i-1].y)*t});break;}
                    a2+=sl;sp.push_back(c.pts[i]);}
                if(sp.size()>=2){auto pc=polyline_to_capsules_extended(sp,c.r,c.r*0.01);
                    apply_capsules_operation(sc,pc,c.z);}
                break;}
        }
        if(k>1)out<<",";
        std::ostringstream hs,is;bool h1=true,i1=true;
        for(const auto&r:sc.regions){
            auto loops=build_capsule_union_region(r.capsules);
            for(const auto&loop:loops){
                auto pts=sample_loop(loop,12);
                if(pts.size()<3)continue;
                double a=polygon_area(pts);
                if(fabs(a)<2.0)continue;
                std::ostringstream*os;bool*fl;
                if(a>=0){os=&hs;fl=&h1;}else{os=&is;fl=&i1;}
                if(!*fl)*os<<",";*fl=false;
                *os<<"[";
                for(std::size_t i=0;i<pts.size();++i){if(i)*os<<",";*os<<"["<<pts[i].x<<","<<pts[i].y<<"]";}
                *os<<"]";}}
        out<<"{\"h\":["<<hs.str()<<"],\"i\":["<<is.str()<<"]}";
    }
    out<<"]}";

    std::ifstream tf("three.min.js");
    std::string tj((std::istreambuf_iterator<char>(tf)),std::istreambuf_iterator<char>());

    std::ofstream fo(filename);if(!fo)return false;
    fo<<"<html><body style=\"margin:0;background:#151a22;overflow:hidden;touch-action:none\">\n";
    fo<<"<div id=\"sp\" style=\"position:fixed;top:8px;left:8px;z-index:9;font:14px sans-serif;color:#fff\"></div>\n";
    fo<<"<canvas id=\"c\"></canvas>\n";
    fo<<"<script>\n"<<tj<<"\n</script>\n<script>\n";
    fo<<"window.onerror=function(m,s,l){document.body.innerHTML='<pre style=\"color:#fff\">'+m+' (line '+l+')</pre>';};\n";
    fo<<"const DATA="<<out.str()<<";\n";
    fo<<R"JS(
const cv=document.getElementById('c');
const renderer=new THREE.WebGLRenderer({canvas:cv,antialias:true});
renderer.setPixelRatio(Math.min(2,window.devicePixelRatio||1));
renderer.setSize(innerWidth,innerHeight);
const scene=new THREE.Scene();scene.background=new THREE.Color(0x151a22);
const camera=new THREE.PerspectiveCamera(40,innerWidth/innerHeight,0.1,5000);
scene.add(new THREE.AmbientLight(0xffffff,0.55));
const dl=new THREE.DirectionalLight(0xffffff,0.85);dl.position.set(0.4,0.8,0.5);scene.add(dl);
const dl2=new THREE.DirectionalLight(0x88aaff,0.25);dl2.position.set(-0.4,-0.3,-0.5);scene.add(dl2);
const stockMat=new THREE.MeshPhongMaterial({color:0xbfc6cf,shininess:30});
function loopShape(pts){const p=new THREE.Path();const q=pts.slice().reverse();
 p.moveTo(q[0][0],q[0][1]);for(let i=1;i<q.length;i++)p.lineTo(q[i][0],q[i][1]);
 p.closePath();return p;}
function buildFrame(fr){
 const meshes=[];
 const shape=new THREE.Shape();
 shape.moveTo(DATA.x0,DATA.y0);shape.lineTo(DATA.x1,DATA.y0);
 shape.lineTo(DATA.x1,DATA.y1);shape.lineTo(DATA.x0,DATA.y1);shape.closePath();
 for(const h of fr.h)shape.holes.push(loopShape(h));
 const g=new THREE.ExtrudeGeometry(shape,{depth:-DATA.zmin,bevelEnabled:false,steps:1});
 g.rotateX(Math.PI/2);meshes.push(new THREE.Mesh(g,stockMat));
 for(const isl of fr.i){
  const s2=new THREE.Shape();const q=isl.slice().reverse();
  s2.moveTo(q[0][0],q[0][1]);for(let i=1;i<q.length;i++)s2.lineTo(q[i][0],q[i][1]);
  s2.closePath();
  const g2=new THREE.ExtrudeGeometry(s2,{depth:-DATA.zmin,bevelEnabled:false,steps:1});
  g2.rotateX(Math.PI/2);meshes.push(new THREE.Mesh(g2,stockMat));}
 return meshes;
}
const cache=new Map();
function getFrame(i){
 if(cache.has(i))return cache.get(i);
 const ms=buildFrame(DATA.frames[i]);
 ms.forEach(m=>{m.visible=false;scene.add(m);});
 cache.set(i,ms);
 return ms;
}
function setFrame(i){
 for(const [k,ms] of cache)ms.forEach(m=>m.visible=(k===i));
 getFrame(i);
 for(let k=i+1;k<=i+3&&k<DATA.frames.length;k++)if(!cache.has(k))setTimeout(()=>getFrame(k),0);
 for(const [k,ms] of cache){ if(k<i-60||k>i+60){ ms.forEach(m=>{scene.remove(m);m.geometry.dispose();}); cache.delete(k);} }
}
const tool=new THREE.Mesh(new THREE.CylinderGeometry(1,1,24,48),
 new THREE.MeshPhongMaterial({color:0xe67300,shininess:60}));
scene.add(tool);
const cx=(DATA.x0+DATA.x1)/2,cy=(DATA.y0+DATA.y1)/2,cz=DATA.zmin/2;
let rot=0.7,tilt=0.5,dist0=220,panX=0,panY=0,fi=-1,speed=1;
const sp=document.getElementById('sp');
function setSpeed(s){speed=s;sp.textContent='x'+s+'  (F100=100mm/min)';}
setSpeed(1);
sp.onclick=()=>setSpeed(speed===1?8:speed===8?32:1);
let ptrs=new Map(),pinchD=0,lastMid=null;
function updateCam(){
 camera.position.set(cx+panX+dist0*Math.cos(tilt)*Math.sin(rot),
  cz+dist0*Math.sin(tilt),cy+panY+dist0*Math.cos(tilt)*Math.cos(rot));
 camera.lookAt(cx+panX,cz,cy+panY);}
function toolAt(T){const a=DATA.tl;
 if(T<=a[0].t)return a[0];
 for(let i=1;i<a.length;i++){if(a[i].t>=T){const p=a[i-1],q=a[i];
   const f=(T-p.t)/Math.max(1e-9,q.t-p.t);
   return {x:p.x+(q.x-p.x)*f,y:p.y+(q.y-p.y)*f,z:q.z,r:q.r};}}
 return a[a.length-1];}
function dist(a,b){return Math.hypot(a.x-b.x,a.y-b.y);}
function mid(a,b){return{x:(a.x+b.x)/2,y:(a.y+b.y)/2};}
addEventListener('pointerdown',e=>{ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});
 if(ptrs.size===2){let p=[...ptrs.values()];pinchD=dist(p[0],p[1]);lastMid=mid(p[0],p[1]);}});
addEventListener('pointermove',e=>{if(!ptrs.has(e.pointerId))return;
 let prev=ptrs.get(e.pointerId),cur={x:e.clientX,y:e.clientY};
 const dx=cur.x-prev.x,dy=cur.y-prev.y;
 if(ptrs.size===1){const s=0.0009*Math.sqrt(dist0/220);
  rot-=dx*s;tilt+=dy*s;
  tilt=Math.max(0.05,Math.min(1.5,tilt));updateCam();}
 else{ptrs.set(e.pointerId,cur);let p=[...ptrs.values()];let d=dist(p[0],p[1]);
  if(pinchD>0)dist0*=Math.pow(pinchD/d,0.15);dist0=Math.max(60,Math.min(1200,dist0));pinchD=d;
  const ps=0.25*Math.sqrt(dist0/220);
  const cr=Math.cos(rot),sr=Math.sin(rot);
  const wx=dx*cr+dy*sr, wy=-dx*sr+dy*cr;
  let m=mid(p[0],p[1]);if(lastMid){panX-=wx*ps;panY-=wy*ps;}
  lastMid=m;updateCam();return;}
 ptrs.set(e.pointerId,cur);});
addEventListener('pointerup',e=>{ptrs.delete(e.pointerId);pinchD=0;lastMid=null;});
addEventListener('wheel',e=>{dist0*=e.deltaY<0?0.95:1.05;dist0=Math.max(60,Math.min(1200,dist0));updateCam();});
addEventListener('resize',()=>{camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();renderer.setSize(innerWidth,innerHeight);});
updateCam();
const t0=performance.now();
function loop(now){
 const L=DATA.frames.length;
 const simT=((now-t0)/1000*speed)%DATA.total;
 const i=Math.max(0,Math.min(L-1,Math.floor(simT/DATA.total*L)-1));
 if(i!==fi){fi=i;setFrame(fi);}
 const cur=toolAt(simT);
 tool.position.set(cur.x,cur.z+12,cur.y);
 tool.scale.set(cur.r,1,cur.r);
 renderer.render(scene,camera);
 requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
)JS";
    fo<<"</script></body></html>\n";
    return fo.good();
}

} // namespace saeg
