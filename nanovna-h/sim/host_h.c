/* Desktop simulator for the JoAT SDR NanoVNA-H interface: renders screens to PPM, fakes the instrument. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include "../jsdr/joat_h.h"
extern const uint8_t x6x10_bits[];
static uint16_t fb[JH][JW]; static long oob; static int shot;
void jh_fill(int x,int y,int w,int h,uint16_t c){ for(int j=y;j<y+h;j++) for(int i=x;i<x+w;i++){ if(i<0||j<0||i>=JW||j>=JH){ oob++; continue; } fb[j][i]=c; } }
static int cw(unsigned char ch){ if(ch<0x16) ch='?'; return 8-(x6x10_bits[(ch-0x16)*10]&7); }
int jh_textw(const char*s,int sz){ int w=0; while(*s) w+=cw((unsigned char)*s++)*sz; return w; }
void jh_text(int x,int y,const char*s,int sz,uint16_t fg,uint16_t bg){
  for(;*s;s++){ unsigned char ch=(unsigned char)*s; if(ch<0x16) ch='?'; const uint8_t*d=&x6x10_bits[(ch-0x16)*10]; int w=cw(ch);
    for(int r=0;r<10;r++){ uint8_t b=d[r]; for(int c=0;c<w;c++,b<<=1) jh_fill(x+c*sz,y+r*sz,sz,sz,(b&0x80)?fg:bg); } x+=w*sz; } }
void jh_line(int x0,int y0,int x1,int y1,uint16_t c){ int dx=abs(x1-x0),sx=x0<x1?1:-1,dy=-abs(y1-y0),sy=y0<y1?1:-1,e=dx+dy;
  for(;;){ jh_fill(x0,y0,1,1,c); if(x0==x1&&y0==y1) break; int e2=2*e; if(e2>=dy){ e+=dy; x0+=sx; } if(e2<=dx){ e+=dx; y0+=sy; } } }
static void snap(const char*n); void jh_delay(int ms){ if(ms>=1000) snap("splash"); }
/* ---- fake instrument: raw = Ed + Er*G/(1-Es*G) ---- */
static uint32_t f0h,f1h; static int sweeping; int dut=3; double f_c=146e6, z_res=42;
static double complex meas[JNPT];
static double complex err_d(double f){ return 0.085*cexp(I*0.4*f/146e6); }
static double complex err_s(double f){ return 0.12*cexp(-I*1.1*f/146e6); }
static double complex err_r(double f){ return 0.92*cexp(I*(0.19+3.0*(f/146e6-1))); }
static double complex dutg(double f){ if(dut==0) return 1; if(dut==1) return -1; if(dut==2) return 0;
  double x=f/f_c; double complex Z=z_res+I*50.0*30.0*(x-1.0/x); return (Z-50)/(Z+50); }
static double freq(int i){ return f0h+(double)(f1h-f0h)*i/(JNPT-1); }
static double complex T[3][JNPT]; static int cal_ok; static double complex stdm[3][JNPT];
void sim_sweep(void){ for(int i=0;i<JNPT;i++){ double f=freq(i); double complex g=dutg(f), m=err_d(f)+err_r(f)*g/(1-err_s(f)*g);
    m+= ((rand()%200)-100)*2e-5 + I*((rand()%200)-100)*2e-5;
    meas[i]= cal_ok ? (m-T[0][i])/(T[2][i]+T[1][i]*(m-T[0][i])) : m; } }
void jh_sweep(uint32_t a,uint32_t b){ f0h=a; f1h=b; sweeping=1; }
void jh_sweep_stop(void){ sweeping=0; }
void jh_gamma(int i,float*re,float*im){ *re=(float)creal(meas[i]); *im=(float)cimag(meas[i]); }
void jh_cal_clear(void){ cal_ok=0; }
void jh_cal_measure(int s){ int keep=cal_ok; cal_ok=0; int d=dut; dut=s==0?0:s==1?1:2; sim_sweep(); for(int i=0;i<JNPT;i++) stdm[s][i]=meas[i]; dut=d; cal_ok=keep; }
void jh_cal_finish(void){ for(int i=0;i<JNPT;i++){ double complex O=stdm[0][i],S=stdm[1][i],L=stdm[2][i];
    T[0][i]=L; T[1][i]=(O+S-2*L)/(O-S); T[2][i]=-2*(O-L)*(S-L)/(O-S); } cal_ok=1; }
void jh_cal_term_get(int t,int i,float*re,float*im){ *re=(float)creal(T[t][i]); *im=(float)cimag(T[t][i]); }
void jh_cal_term_set(int t,int i,float re,float im){ T[t][i]=re+I*im; }
void jh_cal_apply(uint32_t a,uint32_t b){ (void)a; (void)b; cal_ok=1; }
static uint8_t pages[15][2048], scratch[2048]; static int pages_init;
uint8_t *jh_scratch(void){ return scratch; }
const uint8_t *jh_page(int p){ if(!pages_init){ memset(pages,0xFF,sizeof pages); pages_init=1; } return pages[p]; }
int jh_page_write(int p,const uint8_t*b){ jh_page(0); memcpy(pages[p],b,2048); return 0; }
int jh_pages(void){ return 15; }
static int clk=1; int jh_clock(void){ return clk; } void jh_clock_set(int m){ clk=m; }
static int settings[3]; int jh_setting(int i){ return settings[i]; } void jh_setting_set(int i,int v){ settings[i]=v; }
unsigned jh_batt_mv(void){ return 3890; }
void jh_touch_cal(void){} void jh_touch_test(void){} int jh_dfu_available(void){ return 1; } void jh_dfu(void){}
const char *jh_core_version(void){ return "VERSION 1.2.52 (DISLORD)"; }
/* ---- harness ---- */
static void snap(const char*n){ char p[64]; snprintf(p,sizeof p,"h%02d_%s.ppm",shot++,n); FILE*f=fopen(p,"wb"); fprintf(f,"P6 %d %d 255\n",JW,JH);
  for(int y=0;y<JH;y++) for(int x=0;x<JW;x++){ uint16_t c=fb[y][x]; unsigned char px[3]={(unsigned char)((c>>8)&0xF8),(unsigned char)((c>>3)&0xFC),(unsigned char)((c<<3)&0xF8)}; fwrite(px,1,3,f); } fclose(f); }
static void sweep(void){ if(sweeping){ sim_sweep(); ju_sweep_done(); } }
static void ev(int e){ ju_event(e,0,0); } static void tap(int x,int y){ ju_event(JE_TOUCH,x,y); }
static double best_swr(double*fbest){ double b=1e9; for(int i=0;i<JNPT;i++){ float re,im; jh_gamma(i,&re,&im); double g=hypot(re,im), s=(1+g)/(1-g); if(s<b){ b=s; *fbest=freq(i); } } return b; }
#define PAD(c,r) 4+(c)*105+50,20+(r)*58+27
#define SIDE(i) 278,22+(i)*36+17
int main(void){
  ju_init(); snap("home1");
  tap(292,217); snap("home2"); tap(292,217); snap("home3"); tap(292,217);       /* > > > back to page 1 */
  tap(PAD(0,0)); snap("2m_measuring"); dut=3; sweep(); snap("2m_raw");
  tap(SIDE(3)); snap("cal_open"); dut=0; ev(JE_OK); snap("cal_short"); dut=1; ev(JE_OK); dut=2; ev(JE_OK); snap("cal_done");
  dut=2; sweep(); { double fb_; printf("cal load best SWR %.3f\n",best_swr(&fb_)); }
  dut=3; sweep(); sweep(); snap("2m_cal_swr"); { double fb_; double s=best_swr(&fb_); printf("antenna best SWR %.3f at %.3f MHz (want 1.19 @ 146)\n",s,fb_/1e6); }
  tap(SIDE(4)); snap("saved"); tap(120,100); sweep(); snap("marker");
  tap(SIDE(0)); sweep(); sweep(); snap("smith");
  tap(SIDE(5)); snap("home_back");
  /* reopen 2M: calibration must come back from storage (quantised) */
  tap(PAD(0,0)); dut=3; sweep(); { double fb_; double s=best_swr(&fb_); printf("restored: best SWR %.3f at %.3f MHz\n",s,fb_/1e6); } snap("2m_restored");
  tap(SIDE(5));
  tap(PAD(1,1)); snap("mesh"); tap(80,100); f_c=866e6; dut=3; sweep(); snap("mesh_us_raw"); tap(SIDE(5)); tap(160,217);
  tap(292,217); tap(PAD(0,0)); snap("rfid"); tap(160,217);
  tap(PAD(1,2)); sweep(); snap("23cm_note"); tap(SIDE(5));
  tap(222,217); snap("menu"); tap(160,16+2*22+10); snap("menu_clock"); tap(160,16+8*22+10); snap("about"); tap(10,10); tap(160,16+9*22+10);
  tap(118,217); snap("custom"); for(const char*k="146";*k;k++){ int d=*k-'0'; int idx= d==0?13: d<=3? 8+(d-1) : d<=6? 4+(d-4) : (d-7); tap(4+(idx%4)*79+37,62+(idx/4)*44+20); }
  tap(4+(11%4)*79+37,62+(11/4)*44+20); for(const char*k="148";*k;k++){ int d=*k-'0'; int idx= d==0?13: d<=3? 8+(d-1) : d<=6? 4+(d-4) : (d-7); tap(4+(idx%4)*79+37,62+(idx/4)*44+20); }
  snap("custom_typed"); tap(4+(14%4)*79+37,62+(14/4)*44+20); sweep(); snap("custom_band");
  printf("shots=%d oob=%ld\n",shot,oob); return oob!=0; }
