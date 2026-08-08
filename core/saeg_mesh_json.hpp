#pragma once
#include <array>

#include "saeg_tess.hpp"

namespace saeg {

inline std::string build_mesh_json(const Scene& s) {
    std::ostringstream out;
    out.precision(4);

    out << "{\"tris\":[";

    bool first = true;

    auto tri = [&](double x0, double y0, double z0,
                   double x1, double y1, double z1,
                   double x2, double y2, double z2,
                   const std::string& c) {
        if (!first) out << ",";
        first = false;
        out << "{\"p\":[[" << x0 << "," << y0 << "," << z0 << "],["
            << x1 << "," << y1 << "," << z1 << "],["
            << x2 << "," << y2 << "," << z2 << "]],\"c\":\"" << c << "\"}";
    };

    std::vector<const Region*> rs;
    for (const auto& r : s.regions) rs.push_back(&r);
    std::sort(rs.begin(), rs.end(),
              [](const Region* a, const Region* b) { return a->z < b->z; });

    for (const Region* r : rs) {
        std::vector<std::vector<Curve>> loops =
            build_capsule_union_region(r->capsules);

        std::string top = depth_color(r->z);

        for (const auto& loop : loops) {
            std::vector<Vec2> pts = sample_loop(loop, 12);

            if (polygon_area(pts) >= 0.0) {
                auto tris = triangulate(pts);
                for (const auto& t : tris) {
                    tri(pts[t[0]].x, pts[t[0]].y, r->z,
                        pts[t[1]].x, pts[t[1]].y, r->z,
                        pts[t[2]].x, pts[t[2]].y, r->z, top);
                }
            }

            for (std::size_t i = 0; i < pts.size(); ++i) {
                std::size_t j = (i + 1) % pts.size();
                double z = r->z, t = s.top_z;

                tri(pts[i].x, pts[i].y, z, pts[j].x, pts[j].y, z,
                    pts[j].x, pts[j].y, t, "#8899aa");
                tri(pts[i].x, pts[i].y, z, pts[j].x, pts[j].y, t,
                    pts[i].x, pts[i].y, t, "#8899aa");
            }
        }
    }

    out << "]}";
    return out.str();
}

inline bool write_scene_viewer(const Scene& s, const char* filename) {
    std::string json = build_mesh_json(s);

    std::ofstream out(filename);
    if (!out) return false;

    out << "<html><body style=\"margin:0;background:#151a22;overflow:hidden;"
        << "touch-action:none\">\n";
    out << "<canvas id=\"c\"></canvas>\n<script>\n";
    out << "const DATA=" << json << ";\n";
    out << R"JS(
const cv=document.getElementById('c');
const gl=cv.getContext('webgl');
let rot=0.7,tilt=0.6,zoom=1,panX=0,panY=0;
let ptrs=new Map(),pinchD=0,lastMid=null;

let pos=[],col=[];
let mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9];
function hex(h){return [parseInt(h.substr(1,2),16)/255,
 parseInt(h.substr(3,2),16)/255,parseInt(h.substr(5,2),16)/255];}
for(const t of DATA.tris){
 const c=hex(t.c);
 for(const p of t.p){
  for(let k=0;k<3;k++){mn[k]=Math.min(mn[k],p[k]);mx[k]=Math.max(mx[k],p[k]);}
  pos.push(p[0],p[1],p[2]);col.push(c[0],c[1],c[2]);
 }
}
const ctr=[(mn[0]+mx[0])/2,(mn[1]+mx[1])/2,(mn[2]+mx[2])/2];
let R=0;
for(let i=0;i<pos.length;i+=3){
 const dx=pos[i]-ctr[0],dy=pos[i+1]-ctr[1],dz=pos[i+2]-ctr[2];
 R=Math.max(R,Math.sqrt(dx*dx+dy*dy+dz*dz));
}
for(let i=0;i<pos.length;i+=3){pos[i]-=ctr[0];pos[i+1]-=ctr[1];pos[i+2]-=ctr[2];}

const vs='attribute vec3 aP;attribute vec3 aC;'+
'uniform float cz,sz,ct,st,sx,sy,ox,oy,dz;varying vec3 vC;'+
'void main(){float x1=aP.x*cz-aP.y*sz;float y1=aP.x*sz+aP.y*cz;'+
'float y2=y1*ct-aP.z*st;float z2=y1*st+aP.z*ct;'+
'gl_Position=vec4(x1*sx+ox,y2*sy+oy,z2*dz,1.0);vC=aC;}';
const fs='precision mediump float;varying vec3 vC;'+
'void main(){gl_FragColor=vec4(vC,1.0);}';
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);
 gl.compileShader(o);return o;}
const pr=gl.createProgram();
gl.attachShader(pr,sh(gl.VERTEX_SHADER,vs));
gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,fs));
gl.linkProgram(pr);gl.useProgram(pr);

const pb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,pb);
gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(pos),gl.STATIC_DRAW);
const aP=gl.getAttribLocation(pr,'aP');gl.enableVertexAttribArray(aP);
gl.vertexAttribPointer(aP,3,gl.FLOAT,false,0,0);
const cb=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,cb);
gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(col),gl.STATIC_DRAW);
const aC=gl.getAttribLocation(pr,'aC');gl.enableVertexAttribArray(aC);
gl.vertexAttribPointer(aC,3,gl.FLOAT,false,0,0);

const U=n=>gl.getUniformLocation(pr,n);
const u={cz:U('cz'),sz:U('sz'),ct:U('ct'),st:U('st'),
 sx:U('sx'),sy:U('sy'),ox:U('ox'),oy:U('oy'),dz:U('dz')};

gl.enable(gl.DEPTH_TEST);
gl.depthFunc(gl.LEQUAL);
gl.clearColor(0.08,0.10,0.13,1);
const N=pos.length/3;

function resize(){
 cv.width=innerWidth;
 cv.height=innerHeight;
 gl.viewport(0,0,cv.width,cv.height);
}
resize();
addEventListener('resize',()=>{resize();draw();});

function draw(){
 gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 let base=0.9/R*zoom;
 let sx=base, sy=base;
 if(cv.width>cv.height){sx=base*cv.height/cv.width;}
 else{sy=base*cv.width/cv.height;}
 gl.uniform1f(u.cz,Math.cos(rot));gl.uniform1f(u.sz,Math.sin(rot));
 gl.uniform1f(u.ct,Math.cos(tilt));gl.uniform1f(u.st,Math.sin(tilt));
 gl.uniform1f(u.sx,sx);gl.uniform1f(u.sy,sy);
 gl.uniform1f(u.ox,panX*2/cv.width);
 gl.uniform1f(u.oy,-panY*2/cv.height);
 gl.uniform1f(u.dz,0.9/R);
 gl.drawArrays(gl.TRIANGLES,0,N);
}

function dist(a,b){return Math.hypot(a.x-b.x,a.y-b.y);}
function mid(a,b){return {x:(a.x+b.x)/2,y:(a.y+b.y)/2};}
addEventListener('pointerdown',e=>{ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY});
 if(ptrs.size==2){let p=[...ptrs.values()];pinchD=dist(p[0],p[1]);lastMid=mid(p[0],p[1]);}});
addEventListener('pointermove',e=>{
 if(!ptrs.has(e.pointerId))return;
 let prev=ptrs.get(e.pointerId),cur={x:e.clientX,y:e.clientY};
 if(ptrs.size==1){rot+=(cur.x-prev.x)*0.01;tilt-=(cur.y-prev.y)*0.01;
  tilt=Math.max(0.1,Math.min(1.4,tilt));}
 else{ptrs.set(e.pointerId,cur);let p=[...ptrs.values()];
  let d=dist(p[0],p[1]);if(pinchD>0)zoom*=d/pinchD;
  zoom=Math.max(0.3,Math.min(8,zoom));pinchD=d;
  let m=mid(p[0],p[1]);if(lastMid){panX+=m.x-lastMid.x;panY+=m.y-lastMid.y;}
  lastMid=m;draw();return;}
 ptrs.set(e.pointerId,cur);draw();});
addEventListener('pointerup',e=>{ptrs.delete(e.pointerId);pinchD=0;lastMid=null;});
addEventListener('wheel',e=>{zoom*=e.deltaY<0?1.1:0.9;
 zoom=Math.max(0.3,Math.min(8,zoom));draw();});
draw();
)JS";
    out << "</script></body></html>\n";

    return out.good();
}

} // namespace saeg
