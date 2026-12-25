#pragma once
#include <math.h>
// Reject gravity, gentle tilts and isolated bumps; look for a reversal of motion.
struct ShakeDetector {
 bool initialized=false,armed=false;
 float gx=0,gy=0,gz=0,px=0,py=0,pz=0,age=0,cooldown=0;
 float strength=0,direction=1;
 bool update(float x,float y,float z,float dt) {
  if(!initialized){gx=x;gy=y;gz=z;initialized=true;return false;}
  dt=fminf(fmaxf(dt,.001f),.2f);age+=dt;cooldown=fmaxf(0,cooldown-dt);
  float k=1-expf(-dt/.35f);gx+=(x-gx)*k;gy+=(y-gy)*k;gz+=(z-gz)*k;
  x-=gx;y-=gy;z-=gz;float m=sqrtf(x*x+y*y+z*z);
  if(age>.5f)armed=false;
  if(cooldown>0||m<.7f)return false;
  float prev=sqrtf(px*px+py*py+pz*pz);
  if(armed&&age>.07f&&x*px+y*py+z*pz<-.25f*m*prev){
   strength=fminf(2.2f,fmaxf(.5f,(m+prev)*.5f));
   direction=fabsf(x)>fabsf(y)?(x>0?1:-1):(y>0?1:-1);
   armed=false;cooldown=.22f;return true;
  }
  if(!armed){px=x;py=y;pz=z;age=0;armed=true;}
  return false;
 }
};
