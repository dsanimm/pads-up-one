// 3D explicit transient conduction: heat one pad of a pads-up part seated in a printed pocket.
// usage: solder_heat part plastic mode ttip/plaser tdwell contact_floor seat   -> prints one CSV row
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <omp.h>
#define DX 1.0e-4
static int NX,NY,NZ; static float *T,*Tn,*kc,*rc; static unsigned char*id;
#define I(x,y,z) ((size_t)(z)*NX*NY+(size_t)(y)*NX+(x))
enum{AIR,PLA,CER,MET,SOL,FR4,CU2};
int main(int c,char**v){
 const char*part=v[1],*pl=v[2],*mode=v[3]; double S=atof(v[4]),dw=atof(v[5]); double floorfrac=atof(v[6]);
 double Tg; double kp=0.2,rcp=1250*1300.; // softening temperature (Tg) per plastic, k W/mK, rho*c J/m3K
 if(!strcmp(pl,"PLA")){Tg=60;kp=.16;rcp=1240*1500.;} else if(!strcmp(pl,"PETG")){Tg=80;kp=.2;rcp=1270*1250.;} else if(!strcmp(pl,"ASA")){Tg=105;kp=.18;rcp=1070*1400.;} else {Tg=147;kp=.2;rcp=1200*1250.;}
 // part body (mm*10 cells), pad size
 int bx,by,bz,px,py; int body; int ground=0;
 if(!strcmp(part,"0603")){bx=16;by=8;bz=5;px=3;py=8;body=CER;}
 else if(!strcmp(part,"0805")){bx=20;by=13;bz=6;px=4;py=13;body=CER;}
 else if(!strcmp(part,"module")){bx=80;by=60;bz=8;px=9;py=15;body=FR4;}        // corner of a castellated radio module, signal pad
 else {bx=80;by=60;bz=8;px=9;py=15;body=FR4;ground=1;}                        // module ground pad on an inner 35um copper plane
 int m=30; NX=bx+2*m;NY=by+2*m;NZ=bz+25+6; size_t N=(size_t)NX*NY*NZ; int top=bz+25; // cells z<top are solid region
 T=malloc(4*N);Tn=malloc(4*N);kc=malloc(4*N);rc=malloc(4*N);id=malloc(N);
 for(size_t i=0;i<N;i++){T[i]=(!strcmp(pl,"PLA"))?45:60; id[i]=AIR;}           // printed part sits on a warm bed
 for(int z=0;z<top;z++)for(int y=0;y<NY;y++)for(int x=0;x<NX;x++) id[I(x,y,z)]=PLA;
 int x0=m,y0=m,z0=top-bz; srand(3);
 for(int z=z0;z<top;z++)for(int y=y0-1;y<=y0+by;y++)for(int x=x0-1;x<=x0+bx;x++){int in=x>=x0&&x<x0+bx&&y>=y0&&y<y0+by; id[I(x,y,z)]=in?body:AIR;} // 0.1 mm clearance gap
 // floor: only a fraction touches (ribs), others get a 0.1 mm air gap below the body
 for(int y=y0;y<y0+by;y++)for(int x=x0;x<x0+bx;x++) if(((x-x0)%10)>=(int)(10*floorfrac+.5)) id[I(x,y,z0-1)]=AIR;
 int pdx=x0, pdy=y0+(by-py)/2; if(body==FR4) pdy=y0+20;
 for(int y=pdy;y<pdy+py;y++)for(int x=pdx;x<pdx+px;x++){ id[I(x,y,top-1)]=MET; id[I(x,y,top)]=SOL; }
 if(ground) for(int y=y0;y<y0+by;y++)for(int x=x0;x<x0+bx;x++) if(id[I(x,y,top-3)]==body) id[I(x,y,top-3)]=CU2;
 if(ground) for(int y=pdy;y<pdy+py;y++)for(int x=pdx;x<pdx+3;x++) id[I(x,y,top-2)]=MET;
 // metals: k capped (0.05-0.1 mm films are isothermal through thickness); plane k kept as 35um copper smeared over 0.1 mm
 double K[]={.03,kp,25,60,50,.35,ground?136:60},R[]={3000,rcp,3.0e6,3.0e6,1.7e6,2.2e6,3.0e6};
 for(size_t i=0;i<N;i++){kc[i]=K[id[i]];rc[i]=R[id[i]];}
 double amax=ground?136/3.0e6:50/1.7e6; double dt=DX*DX/(6.3*amax); double hc=2.0e4; // wetted-tip contact conductance, W/m2K
 int laser=!strcmp(mode,"laser"); double Lh=1.7e6*0+3.8e8*1.0; // latent heat of solder J/m3 (~45 J/g * 8.5)
 double melt=(c>7)?atof(v[7]):139; double *lat=calloc(px*py,8);
 double tm=-1,t240=-1,tcool=-1; long steps=(long)((dw+4.0)/dt); double pmax=0; double tpad_end=0; 
 double q=laser? S/(px*py*DX*DX):0;
 float *Tpk=malloc(4*N); memcpy(Tpk,T,4*N); double bodymax=0;
 float*GX=calloc(N,4),*GY=calloc(N,4),*GZ=calloc(N,4),*CC=calloc(N,4);
 for(int z=0;z<NZ;z++)for(int y=0;y<NY;y++)for(int x=0;x<NX;x++){ size_t i=I(x,y,z); CC[i]=dt/(DX*DX*rc[i]);
  #define H(a,b) (2*(a)*(b)/((a)+(b)))
  if(x<NX-1)GX[i]=H(kc[i],kc[i+1]); if(y<NY-1)GY[i]=H(kc[i],kc[i+NX]); if(z<NZ-1)GZ[i]=H(kc[i],kc[i+(size_t)NX*NY]); }
 memcpy(Tn,T,4*N);
 for(long s=0;s<steps;s++){ double t=s*dt; int on=t<dw;
  size_t P=(size_t)NX*NY;
  #pragma omp parallel for schedule(static)
  for(int z=1;z<NZ-1;z++)for(int y=1;y<NY-1;y++){ size_t b0=I(0,y,z); float*restrict tn=Tn+b0,*restrict pk=Tpk+b0; const float*restrict t0=T+b0,*restrict gx=GX+b0,*restrict gy=GY+b0,*restrict gz=GZ+b0,*restrict cc=CC+b0;
   #pragma omp simd
   for(int x=1;x<NX-1;x++){ float Ti=t0[x]; float f=gx[x]*(t0[x+1]-Ti)+gx[x-1]*(t0[x-1]-Ti)+gy[x]*(t0[x+NX]-Ti)+gy[x-NX]*(t0[(long)x-NX]-Ti)+gz[x]*(t0[x+P]-Ti)+gz[(long)x-(long)P]*(t0[(long)x-(long)P]-Ti); tn[x]=Ti+cc[x]*f; pk[x]=tn[x]>pk[x]?tn[x]:pk[x]; } }
  for(int y=pdy;y<pdy+py;y++)for(int x=pdx;x<pdx+px;x++){ size_t i=I(x,y,top); int k=(y-pdy)*px+(x-pdx); double Tnew=Tn[i]; if(on){ double qq=laser? q : hc*(S-T[i]); Tnew+=dt*qq/(DX*rc[i]); }
   if(Tnew>melt&&lat[k]<Lh){ double e=(Tnew-melt)*rc[i]; double use=fmin(e,Lh-lat[k]); lat[k]+=use; Tnew-=use/rc[i]; } else if(Tnew<melt&&lat[k]>0){ double e=(melt-Tnew)*rc[i]; double use=fmin(e,lat[k]); lat[k]-=use; Tnew+=use/rc[i]; } Tn[i]=Tnew; if(Tnew>Tpk[i])Tpk[i]=Tnew; }
  float*w=T;T=Tn;Tn=w;
  if(s%50==0){ double mn=1e9; for(int y=pdy;y<pdy+py;y++)for(int x=pdx;x<pdx+px;x++){ double q2=T[I(x,y,top-1)]; if(q2<mn)mn=q2; }
   if(on){ if(tm<0&&mn>melt+30)tm=t; if(t240<0&&mn>240)t240=t; tpad_end=mn; } else if(tcool<0&&mn<melt-15) tcool=t-dw; }
 }
 double vol=0,deep=0,volhot=0; for(int z=1;z<top;z++)for(int y=1;y<NY-1;y++)for(int x=1;x<NX-1;x++){ size_t i=I(x,y,z); if(id[i]==PLA){ if(Tpk[i]>pmax)pmax=Tpk[i]; if(Tpk[i]>Tg)vol+=1e-3; if(Tpk[i]>Tg+80)volhot+=1e-3; } }
 // depth of softening measured sideways from the pocket wall at the pad, and under the part floor
 int d=0; int ym=pdy+py/2; for(int x=x0-2;x>0;x--){ int hot=0; for(int z=z0;z<top;z++) if(Tpk[I(x,ym,z)]>Tg)hot=1; if(hot)d++; else break; }
 int df=0; for(int z=z0-1;z>0;z--){ int hot=0; for(int x=x0;x<x0+bx;x++) if(id[I(x,ym,z)]==PLA&&Tpk[I(x,ym,z)]>Tg)hot=1; if(hot)df++; else if(z<z0-1)break; }
 double other=0; if(body==CER){ for(int y=y0;y<y0+by;y++) other=fmax(other,Tpk[I(x0+bx-1,y,top-1)]); }
 printf("%s,%s,%s,%.0f,%.2f,%.2f,%.0f,%.3f,%.3f,%.0f,%.2f,%.0f,%.2f,%.2f,%.1f,%.1f,%.0f\n",part,pl,mode,S,dw,floorfrac,melt,tm,t240,tpad_end,tcool,pmax,vol,volhot,d*.1,df*.1,other);
}
