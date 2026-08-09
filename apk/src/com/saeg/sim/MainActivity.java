package com.saeg.sim;
import android.app.Activity;import android.os.Bundle;import android.opengl.GLSurfaceView;
import javax.microedition.khronos.egl.EGLConfig;import javax.microedition.khronos.opengles.GL10;
public class MainActivity extends Activity{
 static{System.loadLibrary("saeggl");}
 GLSurfaceView v;
 public void onCreate(Bundle b){super.onCreate(b);
  v=new GLSurfaceView(this);v.setEGLContextClientVersion(3);
  v.setRenderer(new R());setContentView(v);}
 class R implements GLSurfaceView.Renderer{
  public void onSurfaceCreated(GL10 g,EGLConfig c){nativeInit();}
  public void onSurfaceChanged(GL10 g,int w,int h){nativeResize(w,h);}
  public void onDrawFrame(GL10 g){nativeDraw();}
 }
 native void nativeInit();native void nativeResize(int w,int h);native void nativeDraw();
}
