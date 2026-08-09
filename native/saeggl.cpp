#include <jni.h>
#include <GLES3/gl3.h>
static GLuint prog, vbo; static float ang=0;
static const char* VS="#version 300 es\nlayout(location=0) in vec2 p;uniform float a;void main(){float c=cos(a),s=sin(a);gl_Position=vec4(mat2(c,-s,s,c)*p,0,1);}";
static const char* FS="#version 300 es\nprecision mediump float;out vec4 o;void main(){o=vec4(0.9,0.45,0.0,1.0);}";
static GLuint comp(GLenum t,const char*s){GLuint sh=glCreateShader(t);glShaderSource(sh,1,&s,0);glCompileShader(sh);return sh;}
extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeInit(JNIEnv*,jobject){
 GLuint vs=comp(GL_VERTEX_SHADER,VS),fs=comp(GL_FRAGMENT_SHADER,FS);
 prog=glCreateProgram();glAttachShader(prog,vs);glAttachShader(prog,fs);glLinkProgram(prog);
 static const float tri[]={0,0.6,-0.6,-0.4,0.6,-0.4};
 glGenBuffers(1,&vbo);glBindBuffer(GL_ARRAY_BUFFER,vbo);glBufferData(GL_ARRAY_BUFFER,sizeof(tri),tri,GL_STATIC_DRAW);
 glClearColor(0.08,0.10,0.13,1);
}
extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeResize(JNIEnv*,jobject,int w,int h){glViewport(0,0,w,h);}
extern "C" JNIEXPORT void JNICALL Java_com_saeg_sim_MainActivity_nativeDraw(JNIEnv*,jobject){
 ang+=0.01f;
 glClear(GL_COLOR_BUFFER_BIT);
 glUseProgram(prog);
 glUniform1f(glGetUniformLocation(prog,"a"),ang);
 glBindBuffer(GL_ARRAY_BUFFER,vbo);
 glEnableVertexAttribArray(0);
 glVertexAttribPointer(0,2,GL_FLOAT,GL_FALSE,0,0);
 glDrawArrays(GL_TRIANGLES,0,3);
}
