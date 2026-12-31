#pragma once
// Niko Show: 80 expressions + 13 cinematic scenes. Include just above renderFrame().
namespace nshow {
#define P(v) ((int)lroundf(v))
static void pix(int x,int y){if(x>=0&&x<128&&y>=0&&y<64)u8g2.drawPixel(x,y);}
static void box(float x,float y,float w,float h){if(w<=0||h<=0)return;int x0=P(x),y0=P(y),x1=x0+max(1,P(w)),y1=y0+max(1,P(h));x0=max(x0,0);y0=max(y0,0);x1=min(x1,128);y1=min(y1,64);if(x1>x0&&y1>y0)u8g2.drawBox(x0,y0,x1-x0,y1-y0);}
static void ln(float a,float b,float c,float d,int w=2){int x0=P(a),y0=P(b),x1=P(c),y1=P(d),dx=abs(x1-x0),sx=x0<x1?1:-1,dy=-abs(y1-y0),sy=y0<y1?1:-1,e=dx+dy;
  for(;;){for(int i=0;i<w;i++)pix(x0,y0+i);if(x0==x1&&y0==y1)break;int e2=2*e;if(e2>=dy){e+=dy;x0+=sx;}if(e2<=dx){e+=dx;y0+=sy;}}}
static void oval(float x,float y,float rx,float ry){int n=max(1,P(ry));for(int i=-n;i<=n;i++){float h=rx*sqrtf(max(0.0f,1.0f-(float)(i*i)/(n*n+n)));box(x-h,y+i,2*h+1,1);}}
static void disc(float x,float y,float r){oval(x,y,max(1.0f,r),max(1.0f,r));}
static void ring(float x,float y,float r){int n=max(12,P(r*7));for(int i=0;i<n;i++){float q=i*6.2832f/n;pix(P(x+cosf(q)*r),P(y+sinf(q)*r));}}
static void tri(float a,float b,float c,float d,float e,float f){u8g2.drawTriangle(P(a),P(b),P(c),P(d),P(e),P(f));}
static void ink(uint8_t c){u8g2.setDrawColor(c);}
static void arc(float x,float y,float rx,float ry,int a0,int a1,int w=2){float px=0,py=0;for(int a=a0;a<=a1;a+=15){float nx=x+cosf(a*.01745f)*rx,ny=y+sinf(a*.01745f)*ry;if(a>a0)ln(px,py,nx,ny,w);px=nx;py=ny;}}
static void rframe(float x,float y,float w,float h,float r){r=min(r,min(w,h)/2);ln(x+r,y,x+w-r,y,1);ln(x+r,y+h,x+w-r,y+h,1);ln(x,y+r,x,y+h-r,1);ln(x+w,y+r,x+w,y+h-r,1);
  arc(x+r,y+r,r,r,180,270,1);arc(x+w-r,y+r,r,r,270,360,1);arc(x+w-r,y+h-r,r,r,0,90,1);arc(x+r,y+h-r,r,r,90,180,1);}
static void heart(float x,float y,float r){disc(x-r/2,y-r/3,r/2+1);disc(x+r/2,y-r/3,r/2+1);tri(x-r-1,y-r/6,x+r+2,y-r/6,x,y+r);}
static void star(float x,float y,float r,float a){for(int i=0;i<5;i++){float p=a+i*1.2566f,q=p+.628f,o=p-.628f;tri(x+cosf(p)*r,y+sinf(p)*r,x+cosf(q)*r*.45f,y+sinf(q)*r*.45f,x+cosf(o)*r*.45f,y+sinf(o)*r*.45f);}disc(x,y,r*.45f);}
static void spiral(float x,float y,float r,float a){float px=x,py=y;for(int i=1;i<30;i++){float q=a+i*.5f,d=r*i/29;float nx=x+cosf(q)*d,ny=y+sinf(q)*d;ln(px,py,nx,ny,1);px=nx;py=ny;}}

enum Eye:uint8_t{E_BALL,E_WIDE,E_DOT,E_HAPPY,E_SHUT,E_LINE,E_HALF,E_ANGRY,E_SAD,E_HEART,E_STAR,E_SPIRAL,E_X,E_CHEV,E_WINK,E_TEAR,E_SHADES,E_FIRE,E_RING,E_DOLLAR,E_UNEVEN,E_SIDE,E_UP,E_SPARK,E_SLIT,E_DROOP,E_GLARE,E_TALL,E_SQUINT,E_MONO,E_DIAMOND,E_WAVE};
static float lid=1; // blink in/out so shows grow from the live face
static void og(float x,float y,float hw,float hh,float s,int spark=1,float gx=.5f,float gy=.5f){
  hw*=s;hh*=s*lid;ink(1);if(hh<=2){ln(x-hw,y,x+hw,y,2);return;}
  box(x-hw+2,y-hh,2*hw-4,2*hh);box(x-hw+1,y-hh+1,2*hw-2,2*hh-2);box(x-hw,y-hh+2,2*hw,2*hh-4);
  if(spark&&hh>=4){ink(0);float sx0=x-hw+2+gx*(2*hw-10),sy0=y-hh+2+gy*(2*hh-11);box(sx0,sy0,4,hh>=7?5:4);if(hh>=6)box(sx0+5,sy0+5,2,2);ink(1);}
}
static void slant(float x,float y,float hw,int sd,float inner,float outer){ink(0);float xi=x-sd*(hw+2),xo=x+sd*(hw+2),top=y-hw-5;tri(xi,top,xo,top,xi,y+inner);tri(xo,top,xo,y+outer,xi,y+inner);ink(1);}
static void eye(uint8_t e,float x,float y,int sd,float t,float s=1){
  float w=10.5f*s;ink(1);
  if(lid<.5f){ln(x-w,y,x+w,y,2);return;}
  switch(e){
  case E_BALL: og(x,y,10.5f,10.5f,s);break;
  case E_WIDE: og(x,y,12,12.5f,s,0);ink(0);box(x-2*s,y-2*s,5*s,5*s);ink(1);break;
  case E_DOT: og(x,y,4.5f,4.5f,s,0);break;
  case E_HAPPY: drawAACurve(x-w,y+2,x,y-10*s,x+w,y+2,2);break;
  case E_SHUT: drawAACurve(x-w,y-1,x,y+9*s,x+w,y-1,2);break;
  case E_LINE: drawAALine(P(x-w),P(y),P(x+w),P(y),1,true);ln(x-w,y+1,x+w,y+1,1);break;
  case E_HALF: og(x,y,10.5f,10.5f,s,1,.5f,.9f);ink(0);box(x-w-1,y-11*s,2*w+3,10*s);ink(1);box(x-w-1,y-2*s,2*w+3,2);break;
  case E_ANGRY: og(x,y,10.5f,10.5f,s,1,.5f,.9f);slant(x,y,w,sd,2*s,-9*s);drawBrowAccent(P(x),P(y+3*s),P(w),P(9*s),-1,sd<0,s);break;
  case E_SAD: og(x,y,10.5f,10.5f,s,1,.3f,.8f);slant(x,y,w,sd,-9*s,1*s);drawBrowAccent(P(x),P(y),P(w),P(10*s),.9f,sd<0,s);break;
  case E_HEART: og(x,y,11,11,s,0);ink(0);heart(x,y,6*s*(1+.2f*sinf(t*9)));break;
  case E_STAR: og(x,y,11,11,s,0);ink(0);star(x,y,9*s,t*2*sd);break;
  case E_SPIRAL: og(x,y,11,11,s,0);ink(0);spiral(x,y,9*s,-t*9*sd);break;
  case E_X: og(x,y,10.5f,10.5f,s,0);ink(0);ln(x-6*s,y-6*s,x+6*s,y+6*s,3);ln(x-6*s,y+6*s,x+6*s,y-6*s,3);break;
  case E_CHEV: ln(x+sd*w,y-5*s,x-sd*3*s,y,3);ln(x-sd*3*s,y,x+sd*w,y+5*s,3);break;
  case E_WINK: if(sd<0)og(x,y,10.5f,10.5f,s);else drawAACurve(x-w,y+2,x,y-10*s,x+w,y+2,2);break;
  case E_TEAR: og(x,y-s,10.5f,10.5f,s);ink(0);box(x-w,y+6*s+sinf(t*9),2*w,2);ink(1);{float d=fmodf(t*20,14);disc(x+sd*6*s,y+12*s+d,2.5f*s);}break;
  case E_SHADES: {float d=min(0.0f,-30+t*40);og(x,y,10.5f,10.5f,s,0);ink(0);box(x-14*s,y-9*s+d,28*s,16*s);ink(1);box(x-12*s,y-7*s+d,24*s,12*s);box(x-sd*27*s,y-7*s+d,28*s,3);ink(0);ln(x-7*s,y+d,x-s,y-5*s+d,2);}break;
  case E_FIRE: og(x,y,10.5f,10.5f,s,0);for(int i=-1;i<=1;i++){float h=(5+3*sinf(t*17+i*2+sd))*s;tri(x+i*7*s-4*s,y-9*s,x+i*7*s+4*s,y-9*s,x+i*8*s,y-10*s-h);}ink(0);tri(x-5*s,y+5*s,x+5*s,y+5*s,x+sinf(t*13)*2,y-7*s);disc(x,y+4*s,4*s);break;
  case E_RING: og(x,y,10.5f,10.5f,s,0);ink(0);box(x-7*s,y-7*s,14*s,14*s);ink(1);box(x-2*s+2*sinf(t*3),y-2*s,5*s,5*s);break;
  case E_DOLLAR: og(x,y,11,11,s,0);ink(0);arc(x,y-3*s,4*s,3*s,90,330,2);arc(x,y+3*s,4*s,3*s,270,510,2);ln(x,y-9*s,x,y+9*s,1);break;
  case E_UNEVEN: if(sd<0)og(x,y,11.5f,13,s);else og(x,y,7,6,s);break;
  case E_SIDE: og(x,y,10.5f,6,s,1,.5f+.5f*sinf(t*2.2f),.5f);break;
  case E_UP: og(x,y,10.5f,10.5f,s,1,.5f+.3f*sinf(t*2),0);drawBrowAccent(P(x),P(y),P(w),P(10*s),.6f,sd<0,s);break;
  case E_SPARK: og(x,y,11.5f,11.5f,s,0);ink(0);star(x-3*s,y-3*s,6*s,t*3);box(x+3*s,y+3*s,3*s,3*s);box(x-5*s,y+5*s,2,2);break;
  case E_SLIT: og(x,y,12,6,s,0);ink(0);box(x-1.5f*s,y-6*s,3*s,12*s);break;
  case E_DROOP: {float k=(sinf(t*1.6f)+1)/2;og(x,y,10.5f,10.5f,s,1,.5f,1);ink(0);box(x-w-1,y-11*s,2*w+3,(9+9*k)*s);ink(1);box(x-w,y-2*s+9*k*s,2*w,2);}break;
  case E_GLARE: og(x,y,11.5f,8,s,0);slant(x,y,w+1,sd,3*s,-7*s);ink(0);box(x-sd*3*s-2,y+2*s,4,4*s);break;
  case E_TALL: og(x,y,6.5f,13+sinf(t*8),s);break;
  case E_SQUINT: og(x,y,11,3.5f,s,0);drawBrowAccent(P(x),P(y),P(w),P(4*s),-.7f,sd<0,s);break;
  case E_MONO: if(sd<0)ln(x-w,y,x+w,y,3);else{og(x,y,9,9,s);ring(x,y,13*s);ln(x+9*s,y+9*s,x+13*s,y+20*s,1);}break;
  case E_DIAMOND: og(x,y,11,11,s,0);ink(0);tri(x-7*s,y,x,y-8*s,x+7*s,y);tri(x-7*s,y,x,y+8*s,x+7*s,y);ink(1);disc(x,y,2*s+sinf(t*7));break;
  case E_WAVE: og(x,y,10.5f,10.5f,s,1,.5f,.8f);ink(0);for(int i=-12;i<=12;i++)box(x+i*s,y-12*s,s+1,(6+3*sinf(i*.5f+t*10))*s);break;
  }
  ink(1);
}
enum Mouth:uint8_t{M_SMILE,M_GRIN,M_FROWN,M_FLAT,M_O,M_BIG_O,M_CAT,M_TONGUE,M_TEETH,M_WAVY,M_SMIRK,M_POUT,M_FANGS,M_YAWN,M_DROOL,M_LAUGH,M_WHISTLE,M_ZIG,M_TRI,M_KISS,M_NONE,M_ROAR,M_CHEW,M_BUBBLE,M_SIP,M_SNORE,M_BLEP,M_GASP};
static void ogMouth(float x,float y,float s,float smile,float open,float round,float wide){
  float a=rig.mouthSmile,b=rig.mouthOpen,c=rig.mouthRound,d=rig.mouthWidth;
  rig.mouthSmile=smile;rig.mouthOpen=open;rig.mouthRound=round;rig.mouthWidth=wide;
  drawAnimatedCurvedMouth(P(x),P(y),s);
  rig.mouthSmile=a;rig.mouthOpen=b;rig.mouthRound=c;rig.mouthWidth=d;
}
static void mouth(uint8_t m,float x,float y,float t,float s=1){
  ink(1); float w=sinf(t*8);
  if(m==M_SMILE){ogMouth(x,y,s,.9f,.15f+.1f*w,0,.9f);return;}
  if(m==M_FROWN){ogMouth(x,y,s,-.9f,.05f,0,.9f);return;}
  if(m==M_O){ogMouth(x,y,s,0,.6f+.15f*w,.9f,.7f);return;}
  pix(P(x),P(y-5*s));s*=.8f;
  switch(m){
  case M_SMILE: arc(x,y-5*s,10*s,7*s,35,145);break;
  case M_GRIN: box(x-15*s,y-3*s,30*s,4*s);disc(x,y,0);tri(x-15*s,y,x+15*s,y,x,y+11*s);tri(x-15*s,y,x-7*s,y+8*s,x+7*s,y+8*s);tri(x+15*s,y,x+7*s,y+8*s,x-7*s,y+8*s);break;
  case M_FROWN: arc(x,y+7*s,10*s,7*s,215,325,3);break;
  case M_FLAT: box(x-7*s,y,14*s,2);break;
  case M_O: ring(x,y+2,(4+w)*s);break;
  case M_BIG_O: disc(x,y+2*s,(8+w)*s);ink(0);disc(x,y+3*s,4*s);break;
  case M_CAT: arc(x-5*s,y-2*s,5*s,5*s,20,160);arc(x+5*s,y-2*s,5*s,5*s,20,160);break;
  case M_TONGUE: box(x-10*s,y-2*s,20*s,2);disc(x+2*w,y+4*s,6*s);ink(0);box(x-10*s,y-9*s,20*s,7*s);ln(x+2*w,y,x+2*w,y+6*s,1);break;
  case M_TEETH: box(x-14*s,y-4*s,28*s,11*s);ink(0);box(x-12*s,y+s,24*s,1);for(int i=-8;i<=8;i+=4)box(x+i*s,y-3*s,1,9*s);break;
  case M_WAVY: for(int i=-12;i<12;i+=4)ln(x+i*s,y+sinf(i*.55f+t*7)*3*s,x+(i+4)*s,y+sinf((i+4)*.55f+t*7)*3*s);break;
  case M_SMIRK: ln(x-9*s,y+2*s,x+2*s,y+2*s);ln(x+2*s,y+2*s,x+11*s,y-4*s);break;
  case M_POUT: arc(x,y+4*s,4*s,4*s,180,360,3);box(x-2*s,y+4*s,5*s,2);break;
  case M_FANGS: box(x-13*s,y-3*s,26*s,3);tri(x-10*s,y,x-4*s,y,x-7*s,y+8*s);tri(x+4*s,y,x+10*s,y,x+7*s,y+8*s);break;
  case M_YAWN: {float k=fabsf(sinf(t*1.7f));oval(x,y+2,(5+4*k)*s,(2+8*k)*s);}break;
  case M_DROOL: ln(x-8*s,y,x+8*s,y);{float d=4+fmodf(t*6,9);box(x+5*s,y,2,d);disc(x+6*s,y+d,2*s);}break;
  case M_LAUGH: {float h=(7+3*fabsf(sinf(t*14)))*s;oval(x,y,12*s,h);ink(0);box(x-13*s,y-h-1,27*s,h);ink(1);box(x-12*s,y,25*s,2);}break;
  case M_WHISTLE: ring(x+6*s,y,3*s);for(int i=0;i<2;i++){float d=fmodf(t*18+i*12,24);disc(x+12+d,y-d/3,1.5f);ln(x+13+d,y-d/3,x+13+d,y-d/3-6,1);}break;
  case M_ZIG: for(int i=-14;i<14;i+=7){ln(x+i*s,y+3*s,x+(i+3.5f)*s,y-3*s);ln(x+(i+3.5f)*s,y-3*s,x+(i+7)*s,y+3*s);}break;
  case M_TRI: tri(x-9*s,y-3*s,x+9*s,y-3*s,x,y+(7+2*w)*s);break;
  case M_KISS: arc(x,y-2*s,4*s,3*s,270,450);arc(x,y+4*s,4*s,3*s,270,450);heart(x+14*s,y-fmodf(t*10,14),4*s);break;
  case M_NONE: break;
  case M_ROAR: {float h=(9+2*sinf(t*30))*s;box(x-17*s,y-h/2,34*s,h+3);ink(0);for(int i=-16;i<16;i+=7){tri(x+i*s,y-h/2,x+(i+6)*s,y-h/2,x+(i+3)*s,y);tri(x+i*s,y+h/2+3,x+(i+6)*s,y+h/2+3,x+(i+3)*s,y+3);}}break;
  case M_CHEW: oval(x+3*sinf(t*5),y+1,7*s,(2+2*fabsf(w))*s);break;
  case M_BUBBLE: ln(x-5*s,y,x+5*s,y);{float r=2+fmodf(t*4,8);ring(x+8*s+r,y,r*s);}break;
  case M_SIP: ring(x,y,3*s);ln(x+2,y+2,x+16*s,y+10*s);box(x+13*s,y+4*s,11*s,11*s);break;
  case M_SNORE: {float r=(3+3*(sinf(t*2.5f)+1))*s;ring(x,y+1,r*.6f);ring(x+8*s,y-2,r);}break;
  case M_BLEP: arc(x,y-6*s,9*s,6*s,35,145);disc(x+4*s,y+3*s,3.5f*s);break;
  case M_GASP: oval(x,y+2,5*s,(8+w)*s);break;
  }
  ink(1);
}
enum Fx:uint8_t{F_NONE,F_Z,F_SWEAT,F_VEIN,F_STEAM,F_HEARTS,F_STARS,F_NOTES,F_BLUSH,F_QUESTION,F_BANG,F_RAIN,F_BOLT,F_SPARKLE,F_DOTS,F_CLOUD,F_WIND,F_CONFETTI,F_FLAMES,F_BULB};
static void fx(uint8_t f,float t){
  ink(1);
  for(int i=0;i<6;i++){
    float a=fmodf(t*.7f+i*.167f,1.0f); int sd=(i&1)?1:-1; float x=64+sd*(46+(i/2)*6),y=50-a*40;
    switch(f){
    case F_Z: if(i<3){float zx=94+a*26,zy=34-a*30,z=3+a*5;ln(zx,zy,zx+z,zy,1);ln(zx+z,zy,zx,zy+z,1);ln(zx,zy+z,zx+z,zy+z,1);}break;
    case F_SWEAT: if(i<2){float dy=18+a*22,dx=64+sd*40;disc(dx,dy,3);tri(dx-3,dy,dx+3,dy,dx,dy-7);}break;
    case F_VEIN: if(i<2){float vx=64+sd*46,vy=14+i*4,k=4+2*sinf(t*12);for(int p=-1;p<=1;p+=2){ln(vx+p*2,vy-k,vx+p*k,vy-2);ln(vx+p*2,vy+k,vx+p*k,vy+2);}}break;
    case F_STEAM: if(a<.8f)ring(64+sd*(38+a*20),22-a*18+(i/2)*3,2+a*5);break;
    case F_HEARTS: heart(x,y,3+a*2);break;
    case F_STARS: {float q=t*4+i*1.047f;star(64+cosf(q)*48,12+sinf(q)*7,4,q);}break;
    case F_NOTES: if(i<4){disc(x,y,2);ln(x+2,y,x+2,y-8,1);ln(x+2,y-8,x+6,y-5,1);}break;
    case F_BLUSH: if(i<3){ln(17+i*5,46,21+i*5,40);ln(99+i*5,46,103+i*5,40);}break;
    case F_QUESTION: if(!i){float b=sinf(t*5)*2;arc(112,18+b,6,6,180,450);box(111,24+b,3,4);box(111,31+b,3,3);}break;
    case F_BANG: if(i<2){float b=fabsf(sinf(t*9))*3;box(108+i*9,12-b,5,13);box(108+i*9,28-b,5,4);}break;
    case F_RAIN: for(int k=0;k<3;k++){float ry=fmodf(t*50+i*13+k*21,62);ln(6+i*23+k*3,ry,4+i*23+k*3,ry+4,1);}break;
    case F_BOLT: if(i<2&&sinf(t*20+i*3)>-.3f){float bx=64+sd*52;ln(bx+4,6,bx-4,22,3);ln(bx-4,22,bx+4,20,3);ln(bx+4,20,bx-4,38,3);}break;
    case F_SPARKLE: {float k=5*fabsf(sinf(t*5+i*1.7f));float px=x,py=8+(i*11)%44;ln(px-k,py,px+k,py,1);ln(px,py-k,px,py+k,1);}break;
    case F_DOTS: if(i<3&&fmodf(t*2,4)>i)disc(98+i*10,10,3);break;
    case F_CLOUD: if(!i){disc(100,10,6);disc(109,7,7);disc(118,11,6);box(100,10,19,7);if(sinf(t*14)>.4f){ln(110,16,105,25);ln(105,25,111,24);ln(111,24,107,33);}}break;
    case F_WIND: {float wx=128-fmodf(t*140+i*47,170);ln(wx,6+i*10,wx+18,6+i*10,1);}break;
    case F_CONFETTI: for(int k=0;k<3;k++){float cy=fmodf(t*30+i*17+k*23,64);box(4+i*22+k*6+3*sinf(t*6+k),cy,3,3);}break;
    case F_FLAMES: {float h=10+8*fabsf(sinf(t*13+i*2));float bx=(i<3)?i*10:98+(i-3)*10;tri(bx,63,bx+10,63,bx+5,63-h-(i%3)*3);}break;
    case F_BULB: if(!i){ring(113,14,7);box(110,21,7,6);if(sinf(t*8)>0)for(int k=0;k<6;k++){float q=k*1.047f;ln(113+cosf(q)*10,14+sinf(q)*10,113+cosf(q)*13,14+sinf(q)*13,1);}}break;
    }
  }
}
// head: 0 = original Niko head, 1 = no head (huge face), 2 = blob, 3 = box robot, 4 = melting
// move: 0 still, 1 bounce, 2 shake, 3 sway, 4 nod, 5 orbit, 6 pulse
struct Ex{const char* say;uint8_t eye,mouth,fx,head,move;};
static const Ex BANK[4][20]={
{ // chill
{"ahh... nice",E_SHUT,M_SMILE,F_NOTES,0,3},{"vibin",E_SHADES,M_SMIRK,F_NOTES,0,4},{"sippin slow",E_HALF,M_SIP,F_NONE,0,0},{"la la laa",E_HAPPY,M_WHISTLE,F_NONE,0,3},
{"no rush, yaar",E_LINE,M_CAT,F_NONE,2,0},{"zen mode",E_SHUT,M_FLAT,F_SPARKLE,1,6},{"peace out",E_WINK,M_BLEP,F_NONE,0,0},{"cloud watching",E_UP,M_O,F_NONE,0,3},
{"good vibes only",E_HAPPY,M_GRIN,F_SPARKLE,0,1},{"just chewing gum",E_HALF,M_BUBBLE,F_NONE,0,0},{"soft day",E_BALL,M_CAT,F_BLUSH,2,0},{"hmm, lovely",E_SIDE,M_SMILE,F_NONE,3,0},
{"melting... nicely",E_DROOP,M_SMIRK,F_NONE,4,0},{"love this song",E_HEART,M_SMILE,F_NOTES,1,3},{"breathe in...",E_SHUT,M_O,F_WIND,1,6},{"cool cool cool",E_SHADES,M_GRIN,F_NONE,1,0},
{"tiny snack?",E_DOT,M_CHEW,F_DOTS,0,0},{"all is well",E_HAPPY,M_TONGUE,F_NONE,3,4},{"starry mood",E_DIAMOND,M_SMILE,F_STARS,2,3},{"stay hydrated",E_WINK,M_SIP,F_SPARKLE,3,0}},
{ // energized
{"LET'S GOOOO",E_STAR,M_LAUGH,F_CONFETTI,0,1},{"I'M SO HYPED",E_WIDE,M_GRIN,F_BOLT,0,2},{"FULL POWER!!",E_FIRE,M_TEETH,F_FLAMES,1,2},{"wheee!",E_CHEV,M_LAUGH,F_WIND,0,1},
{"IDEA! IDEA!",E_UP,M_TRI,F_BULB,3,1},{"love this ride!",E_HEART,M_GRIN,F_HEARTS,0,6},{"party time!",E_HAPPY,M_TONGUE,F_CONFETTI,2,3},{"ZOOM ZOOM",E_TALL,M_BIG_O,F_WIND,1,2},
{"you're awesome",E_SPARK,M_CAT,F_SPARKLE,0,1},{"ka-CHING!",E_DOLLAR,M_GRIN,F_SPARKLE,3,1},{"beat drop!",E_X,M_LAUGH,F_NOTES,1,6},{"catch me!",E_WINK,M_TONGUE,F_BOLT,2,5},
{"whoa whoa WHOA",E_SPIRAL,M_BIG_O,F_STARS,0,5},{"ready. set. GO",E_GLARE,M_SMIRK,F_FLAMES,0,2},{"high five!",E_DIAMOND,M_LAUGH,F_BANG,1,1},{"one more lap!",E_BALL,M_TRI,F_SWEAT,2,1},
{"boing boing",E_UNEVEN,M_BLEP,F_NONE,2,1},{"main character!",E_SHADES,M_TEETH,F_SPARKLE,1,6},{"EEEEE!!",E_WAVE,M_GASP,F_HEARTS,0,2},{"champion!",E_STAR,M_KISS,F_STARS,3,3}},
{ // grumpy
{"what. do. you want",E_HALF,M_FLAT,F_DOTS,0,0},{"GRRRRR",E_ANGRY,M_TEETH,F_VEIN,0,2},{"I AM SO DONE",E_GLARE,M_ROAR,F_FLAMES,1,2},{"hmph!",E_SQUINT,M_POUT,F_STEAM,0,0},
{"seriously?!",E_UNEVEN,M_ZIG,F_QUESTION,0,0},{"don't poke me",E_SLIT,M_FROWN,F_NONE,3,0},{"steam coming out",E_ANGRY,M_ZIG,F_STEAM,2,6},{"zip it",E_LINE,M_ZIG,F_NONE,3,0},
{"side eye activated",E_SIDE,M_FROWN,F_NONE,0,0},{"my own cloud",E_DROOP,M_FROWN,F_CLOUD,0,0},{"BURN IT ALL",E_FIRE,M_FANGS,F_FLAMES,0,2},{"I will bite",E_GLARE,M_FANGS,F_VEIN,2,6},
{"rude.",E_DOT,M_FLAT,F_BANG,1,0},{"ugh, traffic",E_X,M_WAVY,F_CLOUD,0,4},{"not impressed",E_MONO,M_POUT,F_NONE,3,0},{"LOUD NOISES",E_CHEV,M_ROAR,F_BOLT,0,2},
{"hangry.",E_SAD,M_DROOL,F_VEIN,2,0},{"plotting...",E_SLIT,M_SMIRK,F_DOTS,0,3},{"leave. me. alone",E_SHUT,M_FROWN,F_RAIN,4,0},{"HOW DARE YOU",E_WIDE,M_ROAR,F_BANG,1,6}},
{ // sleepy
{"zzz...",E_SHUT,M_SNORE,F_Z,0,4},{"*yaaawn*",E_SHUT,M_YAWN,F_NONE,0,3},{"5 more minutes",E_DROOP,M_FLAT,F_Z,0,4},{"dreaming of momos",E_SHUT,M_DROOL,F_HEARTS,2,0},
{"wha- I'm awake",E_UNEVEN,M_WAVY,F_QUESTION,0,0},{"counting sheep...",E_UP,M_O,F_DOTS,3,0},{"so... cozy",E_HAPPY,M_CAT,F_BLUSH,2,6},{"brain.exe stopped",E_LINE,M_DROOL,F_DOTS,3,0},
{"melting into bed",E_DROOP,M_WAVY,F_Z,4,0},{"one eye open",E_MONO,M_FLAT,F_NONE,0,0},{"need. chai.",E_HALF,M_SIP,F_STEAM,0,4},{"sleep talking...",E_SHUT,M_CHEW,F_NOTES,1,3},
{"snot bubble!",E_LINE,M_BUBBLE,F_Z,1,4},{"is it monday?",E_SAD,M_FROWN,F_CLOUD,0,0},{"seeing stars...",E_SPIRAL,M_YAWN,F_STARS,1,5},{"blanket pls",E_TEAR,M_POUT,F_WIND,2,2},
{"nap champion",E_CHEV,M_BLEP,F_SPARKLE,0,3},{"loading... 2%",E_RING,M_FLAT,F_DOTS,3,0},{"night night",E_WINK,M_KISS,F_SPARKLE,0,3},{"mmm... pillow",E_SQUINT,M_SMILE,F_Z,4,3}}};

static void head(float cx,float cy,float sc,float squash,float earL,float earR,float cheek){
  float a=rig.squash,b=rig.earTiltL,c=rig.earTiltR,d=rig.cheekPuff;
  rig.squash=squash;rig.earTiltL=earL;rig.earTiltR=earR;rig.cheekPuff=cheek;ink(1);
  drawPokemonMochiBody(P(cx),P(cy),sc);
  rig.squash=a;rig.earTiltL=b;rig.earTiltR=c;rig.cheekPuff=d;
}
static void face(const Ex& e,float t,float cx,float cy,float sc){
  if(e.move==1)cy-=fabsf(sinf(t*8))*4*sc; if(e.move==2){cx+=sinf(t*37)*2.5f;cy+=sinf(t*29)*1.5f;}
  if(e.move==3)cx+=sinf(t*3)*6; if(e.move==4)cy+=sinf(t*3.5f)*2.5f; if(e.move==5){cx+=cosf(t*6)*4;cy+=sinf(t*6)*2;}
  if(e.move==6)sc*=1+.07f*sinf(t*7);
  float sq=0,el=0,er=0,ch=e.fx==F_BLUSH||e.fx==F_HEARTS?.9f:.25f;
  if(e.head==1){sc*=1.12f;el=er=.9f;} if(e.head==2){sq=.5f*sinf(t*6);el=sinf(t*6);er=-el;}
  if(e.head==3){el=.8f;er=-.3f;} if(e.head==4){sq=.8f;el=er=-.9f;}
  if(e.eye==E_ANGRY||e.eye==E_GLARE||e.eye==E_FIRE){el=er=-.6f;}
  head(cx,cy,sc,sq,el,er,ch);
  eye(e.eye,cx-16*sc,cy-2*sc,-1,t,sc*.95f);eye(e.eye,cx+16*sc,cy-2*sc,1,t,sc*.95f);mouth(e.mouth,cx,cy+14*sc,t,sc);
  fx(e.fx,t);
}
static void banner(const char* s){
  u8g2.setFont(u8g2_font_6x10_tr);int w=u8g2.getStrWidth(s)+8,x=64-w/2;
  ink(0);box(x,1,w,13);ink(1);ln(x+1,1,x+w-2,1,1);ln(x+1,13,x+w-2,13,1);ln(x,2,x,12,1);ln(x+w-1,2,x+w-1,12,1);
  ln(x+w-16,14,x+w-12,14,1);pix(x+w-14,15);pix(x+w-13,16);u8g2.drawStr(x+4,11,s);
}
// ---------- cinematics ----------
static void zoomFace(float cx,float cy,float k,uint8_t e,uint8_t m,float t){
  float ear=(e==E_ANGRY||e==E_FIRE||e==E_DROOP)?-.6f:.5f;
  if(k<=1.5f)head(cx,cy,max(.55f,k),0,ear,ear,.25f);
  else{rframe(cx-34*k,cy-23*k,68*k,46*k,11*k);} // too close: only the head outline fits
  eye(e,cx-16*k,cy-2*k,-1,t,k*.95f);eye(e,cx+16*k,cy-2*k,1,t,k*.95f);mouth(m,cx,cy+14*k,t,k);
}
static void cracks(float x,float y,float g){
  ink(2);for(int i=0;i<9;i++){float a=i*.698f+.3f,px=x,py=y;for(int j=1;j<=4;j++){float d=j*(9+(i*7)%6)*g,q=a+((i*j*5)%7-3)*.09f;float nx=x+cosf(q)*d,ny=y+sinf(q)*d;ln(px,py,nx,ny,1);px=nx;py=ny;}}ink(1);
}
static void blast(float t){ // swell, flash, shards, reassemble
  if(t<1.3f){float k=1+t*.5f,j=t*4;zoomFace(64+sinf(t*55)*j,34+sinf(t*47)*j*.6f,k,E_FIRE,M_ROAR,t);fx(F_STEAM,t*3);fx(F_VEIN,t);banner("GRRRRR...");}
  else if(t<1.45f){box(0,0,128,64);}
  else if(t<2.8f){float a=t-1.45f;for(int i=0;i<34;i++){float q=i*2.399f,v=30+(i*37)%60,x=64+cosf(q)*v*a,y=32+sinf(q)*v*a+18*a*a;if(i%3)box(x,y,2+i%4,2+i%3);else tri(x,y,x+7,y+2,x+2,y+8);}
    for(int i=0;i<12;i++){float q=i*.524f,r=20+a*25;ln(64+cosf(q)*10,32+sinf(q)*8,64+cosf(q)*r*(i%2?1:.6f),32+sinf(q)*r*.6f*(i%2?1:.6f),2);}
    ink(0);box(40,24,49,17);ink(1);u8g2.setFont(u8g2_font_logisoso16_tr);u8g2.drawStr(43,40,"BOOM!");}
  else{float k=min(1.0f,(t-2.8f)/.7f),e=1-k;for(int i=0;i<24;i++){float q=i*2.399f;box(64+cosf(q)*80*e+((i%6)-3)*8*k,34+sinf(q)*60*e+((i/6)-2)*8*k,3,3);}
    if(k>=1){zoomFace(64,38,.85f,E_HALF,M_WAVY,t);fx(F_STEAM,t);banner("...i'm calm now");}}
}
// ---------- proportional driving layer (everything scales with sensor intensity) ----------
static float eB=0,eA=0,eC=0,side=1,anger=0,peak=0,hitP=0;
static uint32_t lastMs=0,testMs=0,hitMs=0,blastMs=0; static int8_t testK=-1;
static float follow(float e,float x,float dt){return e+(x-e)*(1-expf(-(x>e?14.0f:4.0f)*dt));}
static float ramp(float x,float a,float b){return max(0.0f,min(1.0f,(x-a)/(b-a)));}
static void sense(uint32_t now){
  float dt=min(0.1f,(now-lastMs)/1000.0f);lastMs=now;
  float b=motion.brakingIntensity,a=motion.accelIntensity,c=motion.corneringIntensity,aEv=motion.accelEventIntensity;
  if(testK>=0){float t=(now-testMs)/1000.0f;if(t>4)testK=-1;else{float v=sinf(t*.7854f);if(testK==0)b=v;if(testK==1)a=aEv=v;if(testK==2)c=v;}}
  eB=follow(eB,b,dt);eA=follow(eA,a,dt);eC=follow(eC,c,dt);
  if(c>.05f)side=testK==2||motion.lateralG>=0?1:-1;
  // grumpy temper: fills with rough driving, drains slowly
  float rough=max(0.0f,b-.25f)+max(0.0f,aEv-.25f)+max(0.0f,c-.25f);
  anger=nikoVibeId==3?max(0.0f,min(1.0f,anger+(rough*.45f-.04f)*dt)):0;
  // brake impact: wait for the peak, then hit the glass as hard as the braking was
  if(eB>.7f&&eB>peak)peak=eB;
  else if(peak>0&&eB<peak-.05f){if(now-hitMs>8000&&nikoMode!=NIKO_MODE_DESK){hitP=ramp(peak,.7f,1);hitMs=now;}peak=0;}
}
// lids/icons are painted over the original live eye, so they grow from nothing
static void eyeLayer(int v,float ex,float ey,int sd,float open,float t,float sc){
  float px=max(6.0f,min(121.0f,ex+rig.gazeX*6.5f*sc)),py=max(10.0f,min(56.0f,ey+rig.gazeY*5*sc));
  float w=10.5f*sc,h=max(1.0f,min(14.0f,10.5f*open*sc));
  if(h<=2)return;
  float inner=0,outer=0,under=0,icon=0;
  if(v==0){inner=outer=.35f*eA+.2f*eC;under=.45f*eC;}
  if(v==1){icon=max(eB,eA);}
  if(v==2){float g=max(max(eB,eA),max(eC,anger));inner=1.0f*g;outer=.1f*g;if(eC>.05f&&sd==(int)side)inner=min(1.2f,inner+.3f*eC);}
  if(v==3){float awake=ramp(eB,0,.6f);inner=outer=max(0.0f,.95f-.45f*eA-.2f*eC)*(1-awake);}
  ink(0);
  if(inner>.03f||outer>.03f){float top=py-h-2,yi=py-h+inner*1.3f*h,yo=py-h+outer*1.3f*h,xi=px-sd*(w+2),xo=px+sd*(w+2);
    tri(xi,top,xo,top,xi,yi);tri(xo,top,xo,yo,xi,yi);}
  if(under>.05f)disc(px,py+h+w*(1.1f-.8f*under),w*1.1f);
  if(icon>.25f){float r=9*sc*ramp(icon,.25f,.8f);if(eB>eA)box(px-r*.5f,py-r*.5f,r,r);else star(px,py,r,t*3*sd);}
  ink(1);
  if(v==2&&inner>.2f)drawBrowAccent(P(px),P(py),P(w),P(h*(1-inner*.5f)),-inner,sd<0,sc);
}
static void teeth(float x,float y,float u,float sc){ // clenched teeth that grow out of the mouth
  float hw=(7+8*u)*sc,hh=(2+9*u)*sc;ink(0);box(x-hw-2,y-hh/2-1,2*hw+4,hh+3);ink(1);box(x-hw,y-hh/2,2*hw,hh);
  if(hh>5){ink(0);box(x-hw+1,y,2*hw-2,1);for(float i=-hw+4;i<hw-2;i+=5)box(x+i,y-hh/2+1,1,hh-2);ink(1);}
}
static void layers(int v,float t,float cx,float cy,float sc){
  float my=cy+14*sc;
  if(v==0){ // chill: breeze, surf wave, floating bubbles
    if(eA>.05f)for(int i=0;i<1+P(eA*5);i++){float x=128-fmodf(t*(40+120*eA)+i*47,160);ln(x,8+i*9,x+6+20*eA,8+i*9,1);}
    if(eC>.05f)for(int i=0;i<128;i+=4)ln(i,62-5*eC+sinf(i*.12f+t*9*side)*5*eC,i+4,62-5*eC+sinf((i+4)*.12f+t*9*side)*5*eC,1);
    if(eB>.05f)for(int i=0;i<1+P(eB*4);i++){float a=fmodf(t*.6f+i*.23f,1);ring((i&1)?16+i*3:112-i*3,54-a*40,1+4*eB);}
  }
  if(v==1){ // energized: rocket flames, drift smoke, tongue out, sparks
    if(eA>.05f)for(int i=-1;i<=1;i+=2){float x=cx+i*(40+2*sinf(t*30))*sc,h=4+24*eA+4*eA*sinf(t*40+i);tri(x-2-5*eA,63,x+2+5*eA,63,x,63-h);}
    if(eC>.05f){for(int i=0;i<P(eC*8);i++){float a=fmodf(t*2.5f+i*.13f,1);ring(cx-side*(38+a*26)*sc,58-a*(i%4)*4,1+a*5*eC);}
      float r=6*eC*sc;disc(cx+side*5*sc,my+2+r*.6f,r);}
    if(eB>.05f)for(int i=0;i<6;i++){float q=i*1.047f+t*3,r=44+8*eB,k=1+4*eB;float x=cx+cosf(q)*r,y=cy+sinf(q)*20;ln(x-k,y,x+k,y,1);ln(x,y-k,x,y+k,1);}
  }
  if(v==2){ // grumpy: teeth, vein, steam, all following the temper
    float g=max(max(eB,eA),max(eC,anger)),u=ramp(g,.3f,1);
    if(u>0)teeth(cx,my,u,sc);
    if(g>.15f){float k=2+6*g+sinf(t*12)*2*g,vx=cx+40*sc,vy=cy-18*sc;for(int p=-1;p<=1;p+=2){ln(vx+p*2,vy-k,vx+p*k,vy-2);ln(vx+p*2,vy+k,vx+p*k,vy+2);}}
    if(anger>.15f)for(int i=0;i<6;i++){float a=fmodf(t*(.5f+anger)+i*.167f,1);ring(64+((i&1)?1:-1)*(40+a*18),24-a*20,1+a*6*anger);}
  }
  if(v==3){ // sleepy: zz when calm, pillow flies past, drool swings out in turns
    float calm=1-ramp(max(eB,eA),0,.5f);
    if(calm>.05f)for(int i=0;i<3;i++){float a=fmodf(t*.4f+i*.33f,1),x=cx+34*sc+a*20,y=cy-8-a*28,z=(2+5*a)*calm;ln(x,y,x+z,y,1);ln(x+z,y,x,y+z,1);ln(x,y+z,x+z,y+z,1);}
    if(eA>.05f){float x=fmodf(t*(30+100*eA),170)-20;rframe(x,54-6*eA,8+10*eA,5+4*eA,2);}
    if(eC>.05f){float x=cx+side*6*sc,d=4+14*eC;ln(x,my+2,x+side*d*.7f,my+2+d*.6f,2);disc(x+side*d*.7f,my+3+d*.6f,1+2*eC);}
    if(eB>.3f){float h=14*ramp(eB,.3f,1);box(8,30-h,5,h);box(8,33,5,4);}
  }
}
static bool impact(int v,float t){ // zooms from the live face, cracks sized by braking force, eases back
  static const uint8_t EY[4]={E_SHUT,E_SPIRAL,E_X,E_LINE},MO[4]={M_KISS,M_WAVY,M_ZIG,M_DROOL};
  static const char* const Q[4]={"boop.","CRAAASH!!","MY FACE!!","SPLAT."};
  float len=1.2f+1.2f*hitP;if(t>len)return false;
  float in=ramp(t,0,.3f),out=ramp(t,len-.45f,len),k=1+(.45f+.45f*hitP)*(in*in-out*out*(3-2*out)*in*in);
  float shake=(t>.3f&&v!=0)?sinf(t*70)*4*hitP*max(0.0f,1-(t-.3f)*2):0;
  zoomFace(64+shake,38,k,EY[v],MO[v],t);
  if(t>.3f&&out<.6f){if(v==0){ring(64,40,(t-.3f)*50);}else cracks(64,30,(.45f+.55f*hitP)*ramp(t,.3f,.45f));banner(Q[v]);}
  return true;
}
static int8_t mode=-1;static uint8_t cur=0,last=255;static uint32_t startMs=0,nextMs=4000;
static void play(int ex,uint32_t now){cur=ex;startMs=now;mode=1;showBubble(BANK[nikoVibeId-1][ex].say,2.9f,now,true);}
} // namespace nshow

// Full-screen moments only (hard brake impact, grumpy blow-up).
bool nikoShowDraw(uint32_t now){
  using namespace nshow;
  sense(now);
  if(nikoVibeId==0||rig.wakingUp){mode=-1;return false;}
  int v=nikoVibeId-1; u8g2.setDrawColor(1);
  if(anger>=1){blastMs=now;anger=0;mode=-1;}
  if(blastMs){float t=(now-blastMs)/1000.0f;if(t<4.4f){blast(t);u8g2.setDrawColor(1);return true;}blastMs=0;}
  if(hitP>0||now-hitMs<2500){if(hitMs&&impact(v,(now-hitMs)/1000.0f)){u8g2.setDrawColor(1);return true;}hitP=0;}
  bool driving=max(eB,max(eA,eC))>.12f||rig.shaking;
  if(driving){if(mode>=0){if(now-startMs<3020)startMs=now-3020;if(now-startMs>3200)mode=-1;}return false;}
  if(mode>=0&&(now-startMs)>3200){mode=-1;nextMs=now+(nikoMode==NIKO_MODE_DESK?4000:2500)+nextRand()%3000u;}
  if(mode<0&&(int32_t)(now-nextMs)>=0){uint8_t n=nextRand()%20;if(n==last)n=(n+1)%20;last=n;play(n,now);}
  return false;
}
// The face on both normal screens: an idle expression, or live driving layers.
bool nikoShowFace(int cx,int cy,float sc){
  using namespace nshow;
  if(nikoVibeId==0||rig.wakingUp)return false;
  int v=nikoVibeId-1; float t=millis()/1000.0f;
  if(mode>=0){float a=(millis()-startMs)/1000.0f;lid=max(0.0f,min(1.0f,min(a,3.2f-a)/.18f));
    face(BANK[v][cur],a,cx,cy,sc);lid=1;u8g2.setDrawColor(1);return true;}
  int tilt=(int)lroundf(motion.lateralG*7.5f); if(nikoMode==NIKO_MODE_DESK)tilt=0;
  float lx=cx-16*sc,rx=cx+16*sc,ly=cy-2*sc+tilt,ry=cy-2*sc-tilt;
  drawPokemonMochiBody(cx,cy,sc);
  drawPokemonMochiEye(P(lx),P(ly),rig.eyeOpenL,rig.joyArcL,rig.hitTimerL,rig.browRaise,true,sc);
  drawPokemonMochiEye(P(rx),P(ry),rig.eyeOpenR,rig.joyArcR,rig.hitTimerR,rig.browRaise,false,sc);
  if(motion.motionSickness<=.38f&&rig.hitTimerL<=.02f){eyeLayer(v,lx,ly,-1,rig.eyeOpenL,t,sc);eyeLayer(v,rx,ry,1,rig.eyeOpenR,t,sc);}
  ink(1);drawAnimatedCurvedMouth(cx,P(cy+14*sc),sc);
  layers(v,t,cx,cy,sc);u8g2.setDrawColor(1);return true;
}
bool nikoShowCommand(const char* c){
  using namespace nshow; uint32_t now=millis();
  if(nikoVibeId==0){Serial.println(F("[SHOW] pick a vibe first"));return false;}
  int k=!strcasecmp(c,"brake")?0:!strcasecmp(c,"accel")?1:!strcasecmp(c,"corner")?2:-1;
  if(k>=0){testK=k;testMs=now;mode=-1;return true;} // 4 s ramp 0 -> full -> 0
  if(!strcasecmp(c,"blast")){blastMs=now;return true;}
  int n=atoi(c);if(n<1||n>20)return false;play(n-1,now);return true;
}
#undef P
