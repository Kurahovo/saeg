#pragma once
#include <array>
#include <cmath>
#include <algorithm>

#include "saeg_depth_region.hpp"

namespace saeg {

inline bool write_scene_sim(const Scene& s0,
                            const std::vector<ToolMove>& moves,
                            const char* filename) {
    (void)s0;
    if (moves.empty()) return false;

    std::vector<ToolMove> mv = moves;
    double gt = 0.0;
    for (size_t i = 0; i < mv.size(); ++i) {
        if (i > 0) {
            double dx = mv[i].x - mv[i-1].x, dy = mv[i].y - mv[i-1].y, dz = mv[i].z - mv[i-1].z;
            double d = std::sqrt(dx*dx + dy*dy + dz*dz);
            double f = (mv[i].t == 0) ? 3000.0 : mv[i].f;
            gt += d / (f / 60.0);
        }
        mv[i].gt = gt;
    }
    double total = gt;

    double x0=1e18,y0=1e18,x1=-1e18,y1=-1e18,zmin=0;
    for(const auto&m:mv){x0=std::min(x0,m.x);y0=std::min(y0,m.y);
      x1=std::max(x1,m.x);y1=std::max(y1,m.y);zmin=std::min(zmin,m.z);}
    double M=10;x0-=M;y0-=M;x1+=M;y1+=M;

    struct Pt{double x,y,gt;};
    struct Seg{double z,r,f;std::vector<Pt>pts;};
    std::vector<Seg>segs;
    double pathlen=0;bool needNew=true;
    for(size_t i=0;i<mv.size();++i){
        const auto&m=mv[i];
        if(m.t==0){ if(!segs.empty()&&segs.back().pts.size()<2)segs.pop_back(); needNew=true; continue; }
        if(m.z>=0.0){ needNew=true; continue; }
        if(segs.empty()||needNew||segs.back().z!=m.z||segs.back().r!=m.r){
            if(!segs.empty()&&segs.back().pts.size()<2)segs.pop_back();
            Seg sg;sg.z=m.z;sg.r=m.r;sg.f=m.f;segs.push_back(sg);needNew=false;
        }
        if(!segs.back().pts.empty()){const auto&p=segs.back().pts.back();pathlen+=std::hypot(m.x-p.x,m.y-p.y);}
        segs.back().pts.push_back({m.x,m.y,m.gt});
    }
    if(!segs.empty()&&segs.back().pts.size()<2)segs.pop_back();

    int F=(int)std::max(300.0,std::min(2000.0,pathlen));

    std::ostringstream tl;tl.precision(4);tl<<"[";
    { bool ft=true;
      for(auto&m:mv){ if(!ft)tl<<",";ft=false;
        tl<<"{\"t\":"<<m.gt<<",\"x\":"<<m.x<<",\"y\":"<<m.y
           <<",\"z\":"<<m.z<<",\"r\":"<<m.r<<",\"m\":"<<m.t<<"}"; }
      tl<<"]"; }

    std::ostringstream out;out.precision(4);
    out<<"{\"x0\":"<<x0<<",\"y0\":"<<y0<<",\"x1\":"<<x1<<",\"y1\":"<<y1
       <<",\"zmin\":"<<zmin<<",\"total\":"<<total<<",\"tl\":"<<tl.str()<<",\"frames\":[";

    for(int k=1;k<=F;++k){
        double T=total*k/F;
        Scene sc=create_stock_scene(x0,y0,x1,y1);
        for(auto&sg:segs){
            std::vector<Vec2>sp;
            for(size_t i=0;i<sg.pts.size();++i){
                if(sg.pts[i].gt<=T)sp.push_back({sg.pts[i].x,sg.pts[i].y});
                else{ if(i>0&&!sp.empty()){ double t0=sg.pts[i-1].gt,t1=sg.pts[i].gt;
                    double f=(T-t0)/std::max(1e-9,t1-t0);
                    sp.push_back({sg.pts[i-1].x+(sg.pts[i].x-sg.pts[i-1].x)*f,
                                  sg.pts[i-1].y+(sg.pts[i].y-sg.pts[i-1].y)*f}); }
                  break; }
            }
            if(sp.size()>=2){ auto pc=polyline_to_capsules_extended(sp,sg.r,sg.r*0.01);
                apply_capsules_operation(sc,pc,sg.z); }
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
                for(size_t i=0;i<pts.size();++i){if(i)*os<<",";*os<<"["<<pts[i].x<<","<<pts[i].y<<"]";}
                *os<<"]";}}
        out<<"{\"h\":["<<hs.str()<<"],\"i\":["<<is.str()<<"]}";
    }
    out<<"]}";

    std::ifstream tf("three.min.js");
    std::string tj((std::istreambuf_iterator<char>(tf)),std::istreambuf_iterator<char>());

    std::ofstream fo(filename);if(!fo)return false;
    fo<<"<meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1,viewport-fit=cover\">\n";
    fo<<"<html><body style=\"margin:0;background:#151a22;overflow:hidden;touch-action:none\">\n";
    fo<<"<div id=\"sp\" style=\"position:fixed;top:calc(8px + env(safe-area-inset-top));left:calc(8px + env(safe-area-inset-left));z-index:9;font:14px sans-serif;color:#fff\"></div>\n";
    fo<<"<div id=\"fps\" style=\"position:fixed;top:calc(8px + env(safe-area-inset-top));right:calc(8px + env(safe-area-inset-right));z-index:9;font:14px monospace;color:#0f0;text-shadow:0 0 2px #000\"></div>\n";
    fo<<"<div id=\"md\" style=\"position:fixed;bottom:calc(8px + env(safe-area-inset-bottom));left:calc(8px + env(safe-area-inset-left));z-index:9;font:14px sans-serif;color:#fff;background:#0008;padding:6px 10px;border-radius:6px\"></div>\n";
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
const frames=DATA.frames.map(buildFrame);
frames.forEach(ms=>ms.forEach(m=>{m.visible=false;scene.add(m);}));
function setFrame(i){frames.forEach((ms,k)=>ms.forEach(m=>m.visible=(k===i)));}
const tool=new THREE.Mesh(new THREE.CylinderGeometry(1,1,24,48),
 new THREE.MeshPhongMaterial({color:0xe67300,shininess:60}));
scene.add(tool);
const C={0:[1,0.25,0.25],1:[0.25,1,0.4],2:[0.25,0.5,1]};
let fullTraj=null,trace=null;
(function(){
 const tl=DATA.tl;const pos=[],col=[];
 for(let i=1;i<tl.length;i++){const a=tl[i-1],b=tl[i];const c=C[b.m]||C[1];
  pos.push(a.x,a.z,a.y,b.x,b.z,b.y);col.push(c[0],c[1],c[2],c[0],c[1],c[2]);}
 const g=new THREE.BufferGeometry();
 g.setAttribute('position',new THREE.Float32BufferAttribute(pos,3));
 g.setAttribute('color',new THREE.Float32BufferAttribute(col,3));
 fullTraj=new THREE.LineSegments(g,new THREE.LineBasicMaterial({vertexColors:true}));
 fullTraj.visible=false;scene.add(fullTraj);
 const tp=[],tc=[];
 for(const p of tl){tp.push(p.x,p.z,p.y);const c=C[p.m]||C[1];tc.push(c[0],c[1],c[2]);}
 const tg=new THREE.BufferGeometry();
 tg.setAttribute('position',new THREE.Float32BufferAttribute(tp,3));
 tg.setAttribute('color',new THREE.Float32BufferAttribute(tc,3));
 tg.setDrawRange(0,0);
 trace=new THREE.Line(tg,new THREE.LineBasicMaterial({vertexColors:true}));
 trace.visible=false;scene.add(trace);
})();
let tmode=0;const md=document.getElementById('md');
function applyTmode(){fullTraj.visible=(tmode===1);trace.visible=(tmode===2);
 md.textContent=['траектория: выкл','траектория: вся','траектория: след'][tmode];}
md.onclick=()=>{tmode=(tmode+1)%3;applyTmode();};
applyTmode();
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
 if(ptrs.size===1){const s=0.0027*Math.pow(dist0/220,0.5);
  rot-=dx*s;tilt+=dy*s;
  tilt=Math.max(0.05,Math.min(1.5,tilt));updateCam();}
 else{ptrs.set(e.pointerId,cur);let p=[...ptrs.values()];let d=dist(p[0],p[1]);
  if(pinchD>0)dist0*=Math.pow(pinchD/d,0.3);dist0=Math.max(60,Math.min(1200,dist0));pinchD=d;
  const ps=0.25*Math.pow(dist0/220,0.5);
  const cr=Math.cos(rot),sr=Math.sin(rot);
  const wx=dx*cr+dy*sr, wy=-dx*sr+dy*cr;
  let m=mid(p[0],p[1]);if(lastMid){panX-=wx*ps;panY-=wy*ps;}
  lastMid=m;updateCam();return;}
 ptrs.set(e.pointerId,cur);});
addEventListener('pointerup',e=>{ptrs.delete(e.pointerId);pinchD=0;lastMid=null;});
addEventListener('wheel',e=>{dist0*=e.deltaY<0?0.9:1.1;dist0=Math.max(60,Math.min(1200,dist0));updateCam();});
addEventListener('resize',()=>{camera.aspect=innerWidth/innerHeight;camera.updateProjectionMatrix();renderer.setSize(innerWidth,innerHeight);});
updateCam();
const fpsEl=document.getElementById('fps');
let framesN=0,fpsT=performance.now();
const t0=performance.now();
let traceIdx=0;
function loop(now){
 const L=frames.length;
 const simT=((now-t0)/1000*speed)%DATA.total;
 const i=Math.max(0,Math.min(L-1,Math.floor(simT/DATA.total*L)-1));
 if(i!==fi){fi=i;setFrame(fi);}
 const cur=toolAt(simT);
 tool.position.set(cur.x,cur.z+12,cur.y);
 tool.scale.set(cur.r,1,cur.r);
 if(tmode===2){
  const tl=DATA.tl;
  if(tl[traceIdx]&&simT<tl[traceIdx].t)traceIdx=0;
  while(traceIdx<tl.length&&tl[traceIdx].t<=simT)traceIdx++;
  trace.geometry.setDrawRange(0,traceIdx);
 }
 renderer.render(scene,camera);
 framesN++;
 if(now-fpsT>=1000){fpsEl.textContent=framesN+' FPS';framesN=0;fpsT=now;}
 requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
)JS";
    fo<<"</script></body></html>\n";
    return fo.good();
}

} // namespace saeg
