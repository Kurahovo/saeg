#include <jni.h>
#include <GLES3/gl3.h>
#include <cmath>
#include "frame_data.h"

static GLuint prog,vbo,ibo;
static float cx,cy,cz,dist,aspect=1,rot=0.7f,tilt=0.5f;

static void persp(float*m,float fovy,float asp,float n,float f){
 for(int i=0;i<16;i++)m[i]=0;
 float t=1.0f/tanf(fovy*0.5f);
 m[0]=t/asp;m[5]=t;m[10]=(f+n)/(n-f);m[11]=-1;m[12]=2*f*n/(n-f);
}
static void lookat(float*m,float ex,float ey,float ez,float tx,float ty,float tz){
 float zx=ex-tx,zy=ey-ty,zz=ez-tz;
 float zl=sqrtf(zx*zx+zy*zy+zz*zz);zx/=zl;zy/=zl;zz/=zl;
 float xx=1*zz-0*zy, xy=0*zx-0*zz, xz=0*zy-1*zx; // cross(up,z), up=(0,1,0)
 float xl=sqrtf(xx*xx+xy*xy+xz*xz);xx/=xl;xy/=xl;xz/=xl;
 float yx=zy*xz-zz*xy, yy=zz*xx-zx*xz, yz=zx*xy-zy*xx;
 m[0]=xx;m[4]=xy;m[8]=xz;m[12]=-(xx*ex+xy*ey+xz*ez);
 m[1]=yx;m[5]=yy;m[9]=yz;m[13]=-(yx*ex+yy*ey+yz*ez);
 m[2]=zx;m[6]=zy;m[10]=zz;m[14]=-(zx*ex+zy*ey+zz*ez);
 m[3]=0;m[7]=0;m[11]=0;m[15]=1;
}
static void mul(float*r,float a,float b){
 float t[16];
 for(int c=0;c<4;c++)for(int r_=0;r_<4;r_++){
  float s=0;for(int k=0;k<4;k++)s+=a[k*4+r_]*b[c*4+k];
  t[c*4+r_]=s;}
 for(int i=0;i<16;i++)r[i]=t[i];
}
static GLuint comp(GLenum t,const char*s){GLuint sh=glCreateShader(t);glShaderSource(sh,1,&s,0);glCompileShader(sh);return sh;}

extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeInit(JNIEnv*,jobject){
 static const char*VS="#version 300 es\nlayout(location=0) in vec3 p;layout(location=1) in vec3 n;uniform mat4 mvp;out vec3 vn;void main(){vn=vec3(n.x,n.z,n.y);gl_Position=mvp*vec4(p.x,p.z,p.y,1.0);}";
 static const char*FS="#version 300 es\nprecision mediump float;in vec3 vn;out vec4 o;void main(){vec3 N=normalize(vn);vec3 base=vec3(0.749,0.776,0.812);vec3 amb=vec3(0.55);vec3 L1=normalize(vec3(0.4,0.8,0.5));vec3 L2=normalize(vec3(-0.4,-0.3,-0.5));float d1=max(dot(N,L1),0.0);float d2=max(dot(N,L2),0.0);vec3 col=base*(amb+vec3(0.85)*d1+vec3(0.533,0.667,1.0)*0.25*d2);o=vec4(col,1.0);}";
 GLuint vs=comp(GL_VERTEX_SHADER,VS),fs=comp(GL_FRAGMENT_SHADER,FS);
 prog=glCreateProgram();glAttachShader(prog,vs);glAttachShader(prog,fs);glLinkProgram(prog);
 glGenBuffers(1,&vbo);glBindBuffer(GL_ARRAY_BUFFER,vbo);glBufferData(GL_ARRAY_BUFFER,sizeof(VERTS),VERTS,GL_STATIC_DRAW);
 glGenBuffers(1,&ibo);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,ibo);glBufferData(GL_ELEMENT_ARRAY_BUFFER,sizeof(IDX),IDX,GL_STATIC_DRAW);
 float x0=1e9,y0=1e9,z0=1e9,x1=-1e9,y1=-1e9,z1=-1e9;
 for(int i=0;i<NVERTS;i++){float x=VERTS[i*6],y=VERTS[i*6+1],z=VERTS[i*6+2];
  if(x<x0)x0=x;if(x>x1)x1=x;if(y<y0)y0=y;if(y>y1)y1=y;if(z<z0)z0=z;if(z>z1)z1=z;}
 cx=(x0+x1)/2;cy=(y0+y1)/2;cz=(z0+z1)/2;
 float dx=x1-x0,dy=y1-y0,dz=z1-z0;
 dist=(dx>dy?dx:dy)>(dz)?(dx>dy?dx:dy):dz;dist*=1.1;
 glEnable(GL_DEPTH_TEST);
 glClearColor(0.08,0.10,0.13,1);
}
extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeResize(JNIEnv*,jobject,int w,int h){aspect=(float)w/h;glViewport(0,0,w,h);}
extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeDraw(JNIEnv*,jobject){
 rot+=0.005f;
 glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
 glUseProgram(prog);
 float P[16],Vw[16],MVP[16];
 persp(P,0.698f,aspect,0.1f,dist*10);
 float ex=cx+dist*cosf(tilt)*sinf(rot), ey=cz+dist*sinf(tilt), ez=cy+dist*cosf(tilt)*cosf(rot);
 lookat(Vw,ex,ey,ez,cx,cz,cy);
 mul(MVP,P,Vw);
 glUniformMatrix4fv(glGetUniformLocation(prog,"mvp"),1,GL_FALSE,MVP);
 glBindBuffer(GL_ARRAY_BUFFER,vbo);glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,ibo);
 glEnableVertexAttribArray(0);glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,24,0);
 glEnableVertexAttribArray(1);glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,24,(void*)12);
 glDrawElements(GL_TRIANGLES,NIDX,GL_UNSIGNED_INT,0);
}
