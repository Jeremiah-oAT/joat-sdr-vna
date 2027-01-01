/* Menus and charts for the VNA6, from JoAT SDR for the NanoVNA-F V3 (ui.c), so that both work the same.
   Copyright (C) 2026 JoAT. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE)
   Four buttons, top to bottom: BACK, LEFT, OK, RIGHT. LEFT and RIGHT move the yellow frame. */
#include "draw.h"
#include "hw.h"
#include "ui.h"
#include "vna.h"
#include "synth.h"
#include "screen.h"
#include "rfsw.h"
#include "adc.h"
#include "store.h"
#include "dfu.h"
#define VERSION "V0.4.1"
extern const int16_t logo_joat[][4], logo_sdr[][4]; extern const int logo_joat_n, logo_sdr_n;
#define BG     RGB(14,18,24)
#define PANEL  RGB(30,42,54)
#define EDGE   RGB(70,90,110)
#define FOCUS  RGB(255,190,0)
#define TXT    RGB(235,240,245)
#define DIM    RGB(140,155,170)
#define ACC    RGB(0,230,120)
#define TRACE  RGB(255,220,0)
#define GRID   RGB(50,64,78)
#define WARN   RGB(255,120,40)
#define TRACE_OUT RGB(150,120,40)
#define BANDC  RGB(0,160,220)
#define THRUC  RGB(0,220,230)
#define FMIN 25000u
#define FMAX 5950000u
typedef struct { const char*name; const char*sub; uint32_t f0,f1; } band_t;   /* kHz */
/* the number of a band is also its place in the store: add new ones at the end */
enum { B_FULL, B_WIDE, B_VLOW, B_CB, B_10M, B_6M, B_AIR, B_2M, B_MARINE, B_VHF, B_315, B_70CM, B_433, B_GMRS, B_UHF, B_RFID, B_ADSB, B_23CM, B_GPS, B_W24,
       B_W5, B_W58, B_FPV, B_MUS, B_MEU, NBANDS };                       /* NBANDS = custom range */
#define NREGION 2
static int region;            /* 0 = US (ITU region 2), 1 = EU (IARU region 1 general plan; some countries differ) */
static const char*const region_name[NREGION]={"US","EU"};
#define BOTH_LOW {"FULL","25-5950",25000,5950000},{"100-3000","WIDE",100000,3000000},{"VHF LOW","25-300",25000,300000},{"CB 11M","26.97-27.41",26965,27405},{"10M","28.0-29.7",28000,29700}
#define BOTH_TOP {"ADS-B","1090",1088000,1092000},{"23CM","1240-1300",1240000,1300000},{"GPS L1","1575.42",1565000,1586000},{"WIFI 2.4G","2.4-2.5 GHZ",2400000,2500000},{"WIFI 5","5.1-5.9 GHZ",5150000,5895000},\
  {"WIFI 5.8G","5.7-5.9 GHZ",5725000,5875000},{"FPV 5.8","5.6-5.9 GHZ",5645000,5945000},{"MESH US","902-928 MHZ",902000,928000},{"MESH EU","863-870 MHZ",863000,870000}
static const band_t bands_r[NREGION][NBANDS]={
 {BOTH_LOW,{"6M","50-54",50000,54000},{"AIRBAND","118-137",118000,137000},{"2M","144-148",144000,148000},{"MARINE","156-162",156000,162025},{"VHF","136-174",136000,174000},
  {"315 MHZ","314-316",314000,316000},{"70CM","420-450",420000,450000},{"ISM 433","433-435",433050,434790},{"GMRS/FRS","462-468",462500,467750},{"UHF","400-480",400000,480000},{"UHF RFID","902-928 MHZ",902000,928000},BOTH_TOP},
 {BOTH_LOW,{"6M","50-52",50000,52000},{"AIRBAND","118-137",118000,137000},{"2M","144-146",144000,146000},{"MARINE","156-162",156000,162025},{"VHF","136-174",136000,174000},
  {"315 MHZ","314-316",314000,316000},{"70CM","430-440",430000,440000},{"ISM 433","433-435",433050,434790},{"PMR446","446.0-446.2",446000,446200},{"UHF","400-480",400000,480000},{"UHF RFID","865-868 MHZ",865000,868000},BOTH_TOP}};
#define bands bands_r[region]
typedef struct { uint8_t view, swr_i, smith_i, cal_done, thru, saved; } bstate_t;
static bstate_t bst[NBANDS+1];
#define SWR_DEFAULT 1   /* 1-3 */
static int kp;                /* keypad: 0 custom range, 1 fox hunt frequency */
static band_t custom;
enum { S_SPLASH, S_GRID, S_BAND, S_MENU, S_CUSTOM, S_GROUP, S_SINT, S_FOX, S_UPDATE };
static int screen, focus, cur, cal_step, cal_pass, live;       /* live: the sweep runs */
static const char*fault;
static const band_t* B(int i){ return i<NBANDS?&bands[i]:&custom; }
#define MS diag.heartbeat
/* ---------- small formatting helpers (no libc) ---------- */
static char* put_u(char*p,uint32_t v){ char t[10]; int n=0; do{t[n++]='0'+v%10; v/=10;}while(v); while(n)*p++=t[--n]; return p; }
static char* put_s(char*p,const char*s){ while(*s)*p++=*s++; return p; }
static char* put_mhz(char*p,uint32_t khz){ p=put_u(p,khz/1000); uint32_t f=khz%1000; if(f){ *p++='.'; *p++='0'+f/100; if(f%100){ *p++='0'+f/10%10; if(f%10)*p++='0'+f%10; } } return p; }
static char* put_fix2(char*p,float v){ if(v<0){*p++='-';v=-v;} uint32_t x=(uint32_t)(v*100.f+0.5f); p=put_u(p,x/100); *p++='.'; *p++='0'+x/10%10; *p++='0'+x%10; return p; }
/* ---------- generic buttons ---------- */
typedef struct { int16_t x,y,w,h; } rect_t;
static void button(rect_t r,const char*l1,const char*l2,int s1,int foc,int dot){
  gfx_fill(r.x,r.y,r.w,r.h,PANEL); gfx_frame(r.x,r.y,r.w,r.h,foc?4:2,foc?FOCUS:EDGE);
  int h1=8*s1, tot=h1+(l2?22:0), y=r.y+(r.h-tot)/2;
  gfx_text(r.x+(r.w-gfx_textw(l1,s1))/2,y,l1,s1,TXT,PANEL);
  if(l2) gfx_text(r.x+(r.w-gfx_textw(l2,2))/2,y+h1+6,l2,2,DIM,PANEL);
  if(dot) gfx_fill(r.x+r.w-22,r.y+10,12,12,ACC); }
static int ro_dirty;
static void toast(const char*m,uint16_t c){ gfx_fill(10,408,580,62,BG); gfx_text(14,426,m,3,c,BG); ro_dirty=1; }
/* ---------- splash ---------- */
static void logo(const int16_t c[][4],int n,int ox,int oy){
  for(int i=0;i<n;i++) gfx_fill(ox+(c[i][0]+20)/2,oy+(c[i][1]+20)/2,c[i][2]/2,c[i][3]/2,RGB(58,58,58));     /* drop shadow */
  for(int i=0;i<n;i++) gfx_fill(ox+c[i][0]/2,oy+c[i][1]/2,c[i][2]/2,c[i][3]/2,BG);                           /* knock-out */
  for(int i=0;i<n;i++) gfx_fill(ox+c[i][0]/2,oy+c[i][1]/2,(c[i][2]-9)/2,(c[i][3]-9)/2,RGB(255,255,255)); }
static const uint32_t qr_j0at[21]={0x1FD17F,0x105741,0x17525D,0x174E5D,0x17515D,0x104F41,0x1FD57F,0x000B00,0x13F197,0x1E8520,0x1774A8,0x0F26E6,0x18FC1B,0x001D2C,0x1FDD1E,0x10512D,0x1757AC,0x175B74,0x17478B,0x104EE6,0x1FD7CA};   /* "HTTPS://J0AT.COM", QR version 1-M (made with OpenCV, decode-checked) */
static void ui_qr(int x,int y,int m){                  /* QR code with a 2-module white quiet zone: (21+4)*m pixels square */
  gfx_fill(x,y,25*m,25*m,RGB(255,255,255));
  for(int r=0;r<21;r++) for(int c=0;c<21;){ if(!((qr_j0at[r]>>(20-c))&1)){ c++; continue; }
    int c0=c; while(c<21&&((qr_j0at[r]>>(20-c))&1)) c++; gfx_fill(x+(2+c0)*m,y+(2+r)*m,(c-c0)*m,m,RGB(0,0,0)); } }
static void splash(void){
  gfx_fill(0,0,LCD_W,LCD_H,BG);
  logo(logo_joat,logo_joat_n,72,6); logo(logo_sdr,logo_sdr_n,130,200);
  const char*t="ANTENNA ANALYZER"; gfx_text((LCD_W-gfx_textw(t,3))/2,410,t,3,ACC,BG);
  const char*v="HTOOL VNA6  -  " VERSION; gfx_text((LCD_W-gfx_textw(v,2))/2,448,v,2,DIM,BG);
  ui_qr(682,282,4); gfx_text(684,390,"J0AT.COM",2,ACC,BG); }
/* ---------- band grid: two pages of pads, then < CUSTOM MENU > along the bottom ---------- */
#define P_MESH (-1)
#define P_SINT (-2)
static const int8_t page_list[2][16]={
  { B_2M,B_70CM,B_VHF,B_UHF,B_6M,  P_MESH,B_GMRS,B_315,B_433,B_RFID,  B_W24,B_W58,B_GPS,B_ADSB,B_AIR,  P_SINT },
  { B_FULL,B_WIDE,B_VLOW,B_W5,B_FPV,  B_CB,B_10M,B_MARINE,B_23CM } };
static const uint8_t page_n[2]={16,9};
static int pg;
#define NPG (page_n[pg])
static rect_t grid_rect(int i){
  if(i<NPG){ rect_t r={(int16_t)(10+(i%5)*157),(int16_t)(46+(i/5)*92),149,84}; return r; }
  i-=NPG;
  if(i==0){ rect_t r={10,418,110,54}; return r; }                    /* < */
  if(i==1){ rect_t r={128,418,320,54}; return r; }                   /* CUSTOM FREQ */
  if(i==2){ rect_t r={456,418,216,54}; return r; }                   /* MENU */
  rect_t r={680,418,110,54}; return r; }                             /* > */
static void grid_item(int i){
  if(i<NPG){ int k=page_list[pg][i];
    if(k==P_MESH) button(grid_rect(i),"MESHTASTIC","US / EU",2,i==focus,bst[B_MUS].saved||bst[B_MEU].saved);
    else if(k==P_SINT) button(grid_rect(i),"SIGINT","SCAN + FOX",2,i==focus,0);
    else button(grid_rect(i),bands[k].name,bands[k].sub,gfx_textw(bands[k].name,3)<=140?3:2,i==focus,bst[k].saved);
    return; }
  int j=i-NPG; button(grid_rect(i),j==0?"<":j==1?"CUSTOM FREQ":j==2?"MENU":">",0,3,i==focus,0); }
static int grid_pos(int band){               /* finds a band's page and position; sets pg; -1 if not on a page */
  for(int p=0;p<2;p++) for(int i=0;i<page_n[p];i++) if(page_list[p][i]==band){ pg=p; return i; }
  return -1; }
/* ---------- Meshtastic: US and EU behind one pad ---------- */
static rect_t grp_rect(int i){ if(i<2){ rect_t r={(int16_t)(10+i*394),110,386,200}; return r; } rect_t r={10,418,780,54}; return r; }
static void grp_item(int i){ int k=B_MUS+i; if(i<2) button(grp_rect(i),bands[k].name,bands[k].sub,3,i==focus,bst[k].saved); else button(grp_rect(i),"BACK",0,3,i==focus,0); }
static void grp_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG);
  gfx_text(10,10,"MESHTASTIC",3,ACC,BG); gfx_text(10,60,"PICK THE FREQUENCY PLAN YOUR NODE USES",2,DIM,BG);
  gfx_text(10,340,"EACH HAS ITS OWN CALIBRATION, WHATEVER THE MENU REGION IS",2,DIM,BG);
  for(int i=0;i<3;i++) grp_item(i); }
static void grid_draw(void){
  gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"JOAT SDR",3,ACC,BG);
  { char t[16]; char*e=put_s(t,"REGION "); e=put_s(e,region_name[region]); *e=0; gfx_text(190,14,t,2,BANDC,BG); }
  gfx_fill(330,16,12,12,ACC); gfx_text(350,14,"= SAVED CAL",2,DIM,BG);
  { char t[12]; char*e=put_s(t,"PAGE "); e=put_u(e,(uint32_t)pg+1); e=put_s(e,"/2"); *e=0; gfx_text(520,14,t,2,DIM,BG); }
  gfx_text(LCD_W-10-gfx_textw(VERSION,2),14,VERSION,2,DIM,BG);
  for(int i=0;i<NPG+4;i++) grid_item(i); }
/* ---------- band screen ---------- */
#define NPT 101
static float g_re[NPT], g_im[NPT];          /* what the charts show: corrected reflection (raw without a calibration) */
static Cx r_a[NPT], r_b[NPT], h21[NPT];     /* raw reflection and RX of the current sweep; TX to RX, corrected */
static uint8_t gap[NPT], h_ok[NPT];         /* no reading at this point / no RX reading */
/* One calibration: the raw reading of each piece, and two ways to leak to the RX port inside the unit:
   C_LEAK is a share of the reflected signal, C_FLOOR is always there. */
enum { C_OPEN, C_SHORT, C_LOAD, C_THRU, C_LEAK, C_FLOOR, C_N };
typedef Cx cal_t[C_N][NPT];
#ifdef HOST
static cal_t calv[NBANDS+1];
#else                                       /* 512 KB at 0x24000000; SIGINT uses the first 0x23000 bytes */
#define calv ((cal_t*)0x24030000u)
_Static_assert(sizeof(cal_t)*(NBANDS+1)<=0x50000u,"calibrations do not fit");
#endif
static cal_t tmpc;                          /* being measured now: the old one stays until all pieces are done */
static int sw_i, have_data, meas_err;
static const float swr_max[4]={2.f,3.f,5.f,10.f}; static const char*const swr_lbl[4]={"SCALE: 1-2","SCALE: 1-3","SCALE: 1-5","SCALE: 1-10"};
static const int smith_zoom[3]={1,2,4}; static const char*const smith_lbl[3]={"SCALE: FULL","SCALE: 2X","SCALE: 4X"};
static uint32_t sw0,sw1;      /* swept range, kHz: band plus a margin each side so off-band resonance is visible */
static int avg_i;                             /* Menu > Sweep: 0 off, 1 = 2x, 2 = 4x */
static int fast;                            /* Menu > Sweep: short readings */
static uint32_t sw_t0, sw_ms; static int sw_new;
static int wide;                             /* Menu > Margin: 0 normal, 1 wide (shows antennas that are far off tune) */
static void range_of(int i,uint32_t*a,uint32_t*z){ const band_t*b=B(i); *a=b->f0; *z=b->f1; if(i>=NBANDS||b->f1-b->f0>=250000u) return;
  uint32_t m=(b->f1-b->f0)/(wide?1:4), c=(b->f0/2+b->f1/2)/(wide?12:50); if(c>m)m=c;
  *a=b->f0>m+FMIN?b->f0-m:FMIN; *z=b->f1+m<FMAX?b->f1+m:FMAX; }
static void sweep_range(int i){ range_of(i,&sw0,&sw1); }
static uint32_t pt_in(uint32_t a,uint32_t z,int i){ return a+((z-a)*(uint32_t)i+(NPT-1)/2)/(NPT-1); }
static uint32_t pt_khz(int i){ return pt_in(sw0,sw1,i); }
static int in_band(int i){ uint32_t f=pt_khz(i); return f>=B(cur)->f0&&f<=B(cur)->f1; }
static float swr_at(int i){ float m=__builtin_sqrtf(g_re[i]*g_re[i]+g_im[i]*g_im[i]); if(m>0.98f)m=0.98f; return (1.f+m)/(1.f-m); }
/* ---------- calibration ---------- */
static Cx cx(float a,float b){ Cx z; z.re=a; z.im=b; return z; }
static Cx sub(Cx a,Cx b){ return cx(a.re-b.re,a.im-b.im); }
static Cx add(Cx a,Cx b){ return cx(a.re+b.re,a.im+b.im); }
static Cx mul(Cx a,Cx b){ return cx(a.re*b.re-a.im*b.im,a.re*b.im+a.im*b.re); }
static float pow2(Cx a){ return a.re*a.re+a.im*a.im; }
static Cx quot(Cx a,Cx b){ float d=pow2(b); if(d<1e-12f) d=1e-12f; return cx((a.re*b.re+a.im*b.im)/d,(a.im*b.re-a.re*b.im)/d); }
/* the band's own calibration, else the FULL one, else -1 */
static int cal_src(void){ return bst[cur].cal_done?cur:bst[B_FULL].cal_done?B_FULL:-1; }
static Cx mid(const Cx*v,uint32_t a,uint32_t z,uint32_t f){            /* between the points of a wider sweep */
  int k=(int)((float)(f-a)*(float)(NPT-1)/(float)(z-a)); if(k>NPT-2) k=NPT-2; while(k&&pt_in(a,z,k)>f) k--; while(k<NPT-2&&pt_in(a,z,k+1)<=f) k++;
  uint32_t a0=pt_in(a,z,k), a1=pt_in(a,z,k+1); float t=a1>a0?(float)(f-a0)/(float)(a1-a0):0.f;
  return cx(v[k].re+(v[k+1].re-v[k].re)*t,v[k].im+(v[k+1].im-v[k].im)*t); }
static Cx piece(int src,int c,int i){ return src==cur?calv[cur][c][i]:mid(calv[src][c],bands[B_FULL].f0,bands[B_FULL].f1,pt_khz(i)); }
static int thru_ok(void){ int s=cal_src(); return s>=0&&bst[s].thru; }
static void apply_cal(int i,int rx){
  int s=cal_src(); Cx m=r_a[i], t=r_b[i];
  if(s>=0){ Cx l=piece(s,C_LOAD,i), a=sub(piece(s,C_OPEN,i),l), b=sub(piece(s,C_SHORT,i),l);       /* one-port open/short/load correction with ideal pieces */
    Cx e11=quot(add(a,b),sub(a,b)), er=mul(a,sub(cx(1.f,0.f),e11)), n=sub(m,l);
    if(rx){ t=sub(sub(t,piece(s,C_FLOOR,i)),mul(piece(s,C_LEAK,i),m)); if(bst[s].thru) t=quot(t,piece(s,C_THRU,i)); }
    m=quot(n,add(er,mul(e11,n))); }
  g_re[i]=m.re; g_im[i]=m.im; if(rx){ h21[i]=t; h_ok[i]=1; } }
static int calok(void){ return cal_src()>=0; }
static int mk_mode, mk_i;                     /* marker: 0 off, 1 move with the buttons, 2 hold; point index */
static rect_t side_rect(int i){ rect_t r={606,(int16_t)(54+i*70),184,64}; return r; }
static void side_item(int i){ bstate_t*s=&bst[cur];
  static const char*const vl[5]={"VIEW: SWR","VIEW: SMITH","VIEW: SPLIT","WATERFALL","VIEW: LEVELS"};
  const char*l=i==0?vl[s->view]:i==1?(s->view==4?"SCALE: 80 DB":s->view==1?smith_lbl[s->smith_i]:swr_lbl[s->swr_i]):i==2?(mk_mode==1?"MARKER: < >":mk_mode?"MARKER: HOLD":"MARKER: OFF"):i==3?"CALIBRATE":i==4?"SAVE":"BACK";
  button(side_rect(i),l,0,2,i==focus,0); }
#define CX 20
#define CY 54
#define CW 570
#define CH 346
static int16_t tx[NPT], ty[NPT]; static uint8_t tl[NPT]; static int16_t tmx, tmy, tkx; static int tr_on;   /* the trace that is on the screen now (for erasing) */
static int se0, se1;
/* ---------- waterfall: history of past sweeps, one byte per point: 64 rows, SWR x 20 */
static uint8_t wfbuf[64*NPT];   /* only rows counted in wf_n are ever read */
static int wf_n, wf_head, wf_sel;            /* rows stored, newest row, selected row (0 = newest) */
#define WFR 64
static uint8_t*wf_row(int k,int w){ int r=wf_head-k; while(r<0) r+=WFR; return wfbuf+r*w; }   /* k sweeps ago */
static void wf_push(const uint8_t*v,int w){ int rows=WFR; wf_head=(wf_head+1)%rows; for(int i=0;i<w;i++) wfbuf[wf_head*w+i]=v[i]; if(wf_n<rows) wf_n++; }
static uint16_t wf_col(float t){              /* 0 = good match / quiet (blue) ... 1 = poor match / strong (red) */
  static const uint8_t st[5][3]={{20,40,170},{0,170,220},{0,200,90},{240,210,0},{230,40,30}};
  if(t<0.f) t=0.f; if(t>1.f) t=1.f; float p=t*4.f; int k=(int)p; if(k>3) k=3; float f=p-(float)k;
  int r=(int)(st[k][0]+(st[k+1][0]-st[k][0])*f), g=(int)(st[k][1]+(st[k+1][1]-st[k][1])*f), b=(int)(st[k][2]+(st[k+1][2]-st[k][2])*f);
  return RGB(r,g,b); }
static int swr_ph;                     /* SWR plot height: full, or shortened when the waterfall is under it */
static void swr_bg(int x,int y,int w,int h){            /* repaint a piece of the SWR plot background (in-band / out-of-band tint) */
  int px=CX+52, py=CY+10, pw=CW-70, ph=swr_ph; if(x<px){ w-=px-x; x=px; } if(y<py){ h-=py-y; y=py; } if(x+w>px+pw) w=px+pw-x; if(y+h>py+ph) h=py+ph-y; if(w<=0||h<=0) return;
  for(int k=0;k<3;k++){ int a=k==0?x:k==1?se0:se1+1, b2=k==0?se0:k==1?se1+1:x+w; if(a<x)a=x; if(b2>x+w)b2=x+w; if(b2>a) gfx_fill(a,y,b2-a,h,k==1?RGB(8,10,14):RGB(22,14,16)); } }
static void chart_swr(int rf){ bstate_t*s=&bst[cur]; const band_t*b=B(cur);
  int px=CX+52, py=CY+10, pw=CW-70, ph=swr_ph; float mx=swr_max[s->swr_i]; int div=s->swr_i==3?3:4; char t[24];
  int e0=px+(int)((float)(pw-2)*(b->f0-sw0)/(sw1-sw0)), e1=px+(int)((float)(pw-2)*(b->f1-sw0)/(sw1-sw0));
  se0=e0; se1=e1;
  if(!rf) swr_bg(px,py,pw,ph);                                                       /* out-of-band area tinted */
  else { for(int i=1;i<NPT;i++){ int x0=tx[i-1],x1=tx[i],y0=ty[i-1],y1=ty[i]; if(y0>y1){int q=y0;y0=y1;y1=q;} swr_bg(x0-1,y0-1,x1-x0+4,y1-y0+4); } swr_bg(tmx,py,1,ph); if(tkx>=0) swr_bg(tkx,py,2,ph); }
  for(int d=0;d<=div;d++){ int y=py+ph-1-(ph-1)*d/div; gfx_fill(px,y,pw,1,GRID);
    if(!rf){ float v=1.f+(mx-1.f)*d/div; char*e=put_fix2(t,v); *e=0; gfx_text(CX,y-8,t,2,DIM,BG); } }
  for(int d=0;d<=4;d++){ int x=px+(pw-1)*d/4; gfx_fill(x,py,1,ph,GRID); }
  gfx_frame(px-1,py-1,pw+2,ph+2,1,EDGE);
  if(cur<NBANDS){ gfx_fill(e0,py,2,ph,BANDC); gfx_fill(e1,py,2,ph,BANDC); }
  if(!rf){ char*e=put_mhz(t,sw0); *e=0; gfx_text(px,py+ph+10,t,2,DIM,BG);
    e=put_mhz(t,sw1); e=put_s(e," MHZ"); *e=0; gfx_text(px+pw-gfx_textw(t,2),py+ph+10,t,2,DIM,BG);
    if(cur<NBANDS){ const char*bl="BAND"; if(e1-e0>gfx_textw(bl,2)+8) gfx_text((e0+e1)/2-gfx_textw(bl,2)/2,py+ph+10,bl,2,BANDC,BG); }
    else { e=put_mhz(t,(sw0+sw1)/2); *e=0; gfx_text(px+pw/2-gfx_textw(t,2)/2,py+ph+10,t,2,DIM,BG); } }
  int lx=0,ly=0,mi=0; float mv=1e9f;
  for(int i=0;i<NPT;i++){ float v=swr_at(i); if(v<mv){mv=v;mi=i;} if(v>mx)v=mx;
    int x=px+(pw-2)*i/(NPT-1), y=py+ph-2-(int)((ph-3)*(v-1.f)/(mx-1.f)); tx[i]=(int16_t)x; ty[i]=(int16_t)y; }
  int x=px+(pw-2)*mi/(NPT-1); tmx=(int16_t)x; if(calok()) gfx_fill(x,py,1,ph,ACC);          /* best-SWR marker only means something once calibrated */
  tkx=-1; if(mk_mode){ tkx=tx[mk_i]; gfx_fill(tkx,py,2,ph,TXT); }                                               /* marker */
  for(int i=1;i<NPT;i++) gfx_line(tx[i-1],ty[i-1],tx[i],ty[i],2,in_band(i)?TRACE:TRACE_OUT);
  (void)lx; (void)ly; tr_on=1; }
static void chart_smith(int rf){ bstate_t*s=&bst[cur]; int z=smith_zoom[s->smith_i];
  int cx=CX+CW/2, cy=CY+CH/2-2, R=160, U=R*z;        /* U = pixels per unit gamma */
  static const float rr[]={0.2f,0.5f,1.f,2.f,5.f};
  if(rf){ for(int i=1;i<NPT;i++) if(tl[i]) gfx_line(tx[i-1],ty[i-1],tx[i],ty[i],2,BG); gfx_fill(tmx-5,tmy-5,11,11,BG); }     /* rub out the old trace and marker */
  gfx_circle_clip(cx,cy,R,cx,cy,R,EDGE);
  if(z==1) gfx_circle_clip(cx,cy,U,cx,cy,R,GRID);
  for(int i=0;i<5;i++){ float r=rr[i];
    gfx_circle_clip(cx+(int)(U*r/(r+1.f)),cy,(int)(U/(r+1.f)),cx,cy,R-1,i==2?EDGE:GRID);        /* constant R */
    gfx_circle_clip(cx+U,cy-(int)(U/r),(int)(U/r),cx,cy,R-1,GRID); gfx_circle_clip(cx+U,cy+(int)(U/r),(int)(U/r),cx,cy,R-1,GRID); } /* constant X */
  gfx_fill(cx-R+1,cy,2*R-2,1,GRID);
  if(!rf){ gfx_text(14,CY+6,z==1?"FULL CHART":z==2?"EDGE = SWR 3":"EDGE = SWR 1.67",2,DIM,BG);
    gfx_fill(14,CY+32,8,8,ACC); gfx_text(28,CY+28,"= 50 OHM",2,DIM,BG); gfx_frame(14,CY+52,9,9,2,TXT); gfx_text(28,CY+50,mk_mode?"= MARKER":"= BAND CENTRE",2,DIM,BG); }
  int lx=0,ly=0,lin=0;
  const band_t*b=B(cur); int ci=(int)((float)(NPT-1)*((b->f0+b->f1)/2-sw0)/(sw1-sw0)+0.5f), mx=cx, my=cy;
  for(int i=0;i<NPT;i++){ float px=g_re[i]*U, py=g_im[i]*U, d2=px*px+py*py, lim=(float)(R-3); int in=1;
    if(d2>lim*lim){ float k=lim/__builtin_sqrtf(d2); in=d2<=(lim*1.15f)*(lim*1.15f)||z==1; px*=k; py*=k; }   /* zoomed charts: far-off points are not joined */
    int x=cx+(int)px, y=cy-(int)py;
    tl[i]=(uint8_t)(i&&in&&lin); tx[i]=(int16_t)x; ty[i]=(int16_t)y;
    if(tl[i]) gfx_line(lx,ly,x,y,2,in_band(i)?TRACE:TRACE_OUT); lx=x;ly=y;lin=in; if(i==(mk_mode?mk_i:ci)){ mx=x; my=y; } }
  tmx=(int16_t)mx; tmy=(int16_t)my; tr_on=2;
  gfx_fill(cx-2,cy-2,5,5,ACC);
  gfx_fill(mx-5,my-5,11,11,BG); gfx_frame(mx-5,my-5,11,11,2,TXT); gfx_fill(mx-2,my-2,5,5,TRACE); }        /* band-centre marker */
static void ro_line(int x,int y,int sc,const char*s,int n,uint16_t c){ char t[52]; int i=0; while(i<n&&s[i]){ t[i]=s[i]; i++; } while(i<n) t[i++]=' '; t[i]=0; gfx_text(x,y,t,sc,c,BG); }
static int wf_y0, wf_y1;                     /* waterfall area on the band screen */
#define WFX (CX+52)
#define WFW (CW-70)
static int wf_cx(int i){ return WFX+WFW*i/NPT; }
static void wf_draw_band(void){               /* whole waterfall: newest sweep at the top */
  float mx=swr_max[bst[cur].swr_i]; int rh=(wf_y1-wf_y0)/WFR; if(rh<1) rh=1; uint16_t pal[32];
  for(int k=0;k<32;k++) pal[k]=wf_col((float)k/31.f);
  for(int k=0;k<WFR;k++){ int y=wf_y0+k*rh;
    if(k>=wf_n){ gfx_fill(WFX,y,WFW,rh,RGB(8,10,14)); continue; }
    const uint8_t*r=wf_row(k,NPT);
    for(int i=0;i<NPT;i++){ float v=(r[i]/20.f-1.f)/(mx-1.f); int c=(int)(v*31.f+0.5f); if(c<0)c=0; if(c>31)c=31;
      int x0=wf_cx(i), x1=wf_cx(i+1); gfx_fill(x0,y,x1-x0,rh,pal[c]); } }
  int yb=wf_y0+WFR*rh;
  gfx_fill(WFX-12,wf_y0,8,yb-wf_y0,BG); gfx_fill(WFX,wf_y0-8,WFW,6,BG); gfx_fill(WFX,yb+2,WFW,6,BG);
  if(cur<NBANDS){ gfx_fill(se0,wf_y0-8,2,6,BANDC); gfx_fill(se1,wf_y0-8,2,6,BANDC); gfx_fill(se0,yb+2,2,6,BANDC); gfx_fill(se1,yb+2,2,6,BANDC); }
  if(mk_mode){ int x=(wf_cx(mk_i)+wf_cx(mk_i+1))/2; gfx_fill(x-1,wf_y0-8,3,6,TXT); gfx_fill(x-1,yb+2,3,6,TXT);
    if(wf_sel<wf_n) gfx_fill(WFX-12,wf_y0+wf_sel*rh,8,rh>2?rh:2,TXT); } }
/* ---------- LEVELS: reflection and TX to RX in dB, which the F V3 does not have ---------- */
static float c_log10(float x){ if(x<1e-30f) return -30.f; union{ float f; uint32_t u; } v={x}; int e=(int)((v.u>>23)&255)-127; v.u=(v.u&0x7FFFFFu)|0x3F800000u;
  float m=v.f-1.f; return ((float)e+m+m*(1.f-m)*(0.442502f+m*(-0.275166f+m*(0.180576f+m*(-0.094256f+m*0.025126f)))))*0.30103f; }
static float db_a(int i){ return 10.f*c_log10(g_re[i]*g_re[i]+g_im[i]*g_im[i]+1e-10f); }
static float db_b(int i){ return 10.f*c_log10(pow2(h21[i])+1e-10f); }
static char* put_db(char*p,float v){ if(v>-0.05f&&v<0.05f) v=0.f; if(v<0.f){ *p++='-'; v=-v; } uint32_t x=(uint32_t)(v*10.f+0.5f); p=put_u(p,x/10); *p++='.'; *p++=(char)('0'+x%10); return put_s(p," DB"); }
static int16_t ty2[NPT];
static int lv_y(float db){ int ph=CH-50, py=CY+10; if(db>10.f) db=10.f; if(db<-80.f) db=-80.f; return py+(int)((10.f-db)*(float)(ph-3)/90.f); }
static void chart_lv(int rf){ int px=CX+52, py=CY+10, pw=CW-70, ph=CH-50; char t[24]; char*e; const band_t*b=B(cur);
  if(!rf){ se0=px+(int)((float)(pw-2)*(b->f0-sw0)/(sw1-sw0)); se1=px+(int)((float)(pw-2)*(b->f1-sw0)/(sw1-sw0)); swr_ph=ph; swr_bg(px,py,pw,ph); }
  else { for(int k=0;k<2;k++){ int16_t*y=k?ty2:ty; for(int i=1;i<NPT;i++){ int y0=y[i-1],y1=y[i]; if(y0>y1){ int q=y0; y0=y1; y1=q; } swr_bg(tx[i-1]-1,y0-1,tx[i]-tx[i-1]+4,y1-y0+4); } } if(tkx>=0) swr_bg(tkx,py,2,ph); }
  for(int d=10;d>=-80;d-=10){ int y=lv_y((float)d); gfx_fill(px,y,pw,1,d?GRID:EDGE); if(!rf){ e=t; if(d<0) *e++='-'; e=put_u(e,(uint32_t)(d<0?-d:d)); *e=0; gfx_text(px-8-gfx_textw(t,2),y-7,t,2,DIM,BG); } }
  for(int d=0;d<=4;d++) gfx_fill(px+(pw-1)*d/4,py,1,ph,GRID);
  gfx_frame(px-1,py-1,pw+2,ph+2,1,EDGE);
  if(cur<NBANDS){ gfx_fill(se0,py,2,ph,BANDC); gfx_fill(se1,py,2,ph,BANDC); }
  if(!rf){ e=put_mhz(t,sw0); *e=0; gfx_text(px,py+ph+10,t,2,DIM,BG); e=put_mhz(t,sw1); e=put_s(e," MHZ"); *e=0; gfx_text(px+pw-gfx_textw(t,2),py+ph+10,t,2,DIM,BG);
    gfx_text(px+112,py+ph+10,"REFLECTED",2,TRACE,BG); gfx_text(px+232,py+ph+10,"TX TO RX",2,THRUC,BG); }
  for(int i=0;i<NPT;i++){ tx[i]=(int16_t)(px+(pw-2)*i/(NPT-1)); ty[i]=(int16_t)lv_y(db_a(i)); ty2[i]=(int16_t)lv_y(h_ok[i]?db_b(i):-80.f); }
  tkx=-1; if(mk_mode){ tkx=tx[mk_i]; gfx_fill(tkx,py,2,ph,TXT); }
  for(int i=1;i<NPT;i++) gfx_line(tx[i-1],ty2[i-1],tx[i],ty2[i],2,THRUC);
  for(int i=1;i<NPT;i++) gfx_line(tx[i-1],ty[i-1],tx[i],ty[i],2,TRACE);
  tr_on=5; }
static void readout(void){                   /* two fixed-width lines, overwritten in place (no blanking between sweeps) */
  if(!live||!have_data){ gfx_fill(10,408,580,62,BG); ro_dirty=0; return; }
  if(ro_dirty){ gfx_fill(10,408,580,62,BG); ro_dirty=0; }
  if(!calok()){ ro_line(14,412,3,"NOT CALIBRATED",32,WARN); ro_line(14,446,2,"CALIBRATE THIS BAND, OR FULL ONCE FOR ALL",48,TXT); return; }
  if(bst[cur].view==4){ char t[52]; char*e; int k=mk_mode?mk_i:0; if(!mk_mode) for(int i=1;i<NPT;i++) if(db_a(i)<db_a(k)) k=i;
    uint32_t f=pt_khz(k), q=sw1-sw0>20000?10:1; e=put_s(t,mk_mode?"MARKER ":"LOWEST "); e=put_mhz(e,f-f%q); e=put_s(e," MHZ"); *e=0; ro_line(14,412,3,t,32,ACC);
    e=put_s(t,"REFLECTED "); e=put_db(e,db_a(k)); if(h_ok[k]){ e=put_s(e,"   TX TO RX "); e=put_db(e,db_b(k)); if(!thru_ok()) e=put_s(e," (RAW)"); } *e=0; ro_line(14,446,2,t,48,TXT); return; }
  const band_t*b=B(cur); char t[52]; int mi=0; float mv=1e9f;
  for(int i=0;i<NPT;i++){ float v=swr_at(i); if(v<mv){mv=v;mi=i;} }
  { int bi=-1; float bv=1e9f; for(int i=0;i<NPT;i++) if(in_band(i)){ float v=swr_at(i); if(v<bv){bv=v;bi=i;} }
    if(bi>=0&&bv<=mv+0.1f){ mv=bv; mi=bi; } }      /* a flat trace has no real dip outside the band: report the in-band best */
  int ci=(int)((float)(NPT-1)*((b->f0+b->f1)/2-sw0)/(sw1-sw0)+0.5f); char*e; uint32_t bf=pt_khz(mi), q=sw1-sw0>20000?10:1;
  if(mv>=10.f) ro_line(14,412,3,"NO MATCH IN THIS RANGE",32,WARN);
  else { e=put_s(t,"BEST SWR "); e=put_fix2(e,mv); e=put_s(e," AT "); e=put_mhz(e,bf-bf%q); e=put_s(e," MHZ"); *e=0; ro_line(14,412,3,t,32,ACC); }
  int zi=mk_mode?mk_i:ci;
  float gr=g_re[zi], gi=g_im[zi], den=(1.f-gr)*(1.f-gr)+gi*gi, zr=50.f*(1.f-gr*gr-gi*gi)/den, zx=50.f*2.f*gi/den; if(zr<0.f) zr=0.f;
  if(mk_mode&&wf_sel>0&&bst[cur].view>=2&&wf_sel<wf_n){ uint32_t mf=pt_khz(mk_i); e=put_s(t,"MARKER "); e=put_mhz(e,mf-mf%q); e=put_s(e," MHZ  SWR ");
    e=put_fix2(e,wf_row(wf_sel,NPT)[mk_i]/20.f); e=put_s(e,"  "); e=put_u(e,(uint32_t)wf_sel); e=put_s(e,wf_sel==1?" SWEEP AGO":" SWEEPS AGO"); *e=0; ro_line(14,446,2,t,48,TXT); return; }
  if(mk_mode){ uint32_t mf=pt_khz(mk_i); e=put_s(t,"MARKER "); e=put_mhz(e,mf-mf%q); e=put_s(e," MHZ  SWR "); e=put_fix2(e,swr_at(mk_i)); e=put_s(e,"  Z "); }
  else if(mv>=10.f){ ro_line(14,446,2,gr>0.5f?"SWR OVER 10: OPEN CIRCUIT OR NOTHING CONNECTED":gr<-0.5f?"SWR OVER 10: LOOKS LIKE A SHORT CIRCUIT":"SWR OVER 10: ANTENNA IS FAR OFF THIS BAND",48,TXT); return; }
  else { e=put_s(t,"CENTRE "); e=put_fix2(e,swr_at(ci)); e=put_s(e,"  Z "); }
  if(zr>2000.f||zx>2000.f||zx<-2000.f) e=put_s(e,"OVER 2K"); else { e=put_u(e,(uint32_t)(zr+0.5f)); e=put_s(e,zx<0?"-J":"+J"); e=put_u(e,(uint32_t)((zx<0?-zx:zx)+0.5f)); } *e=0;
  if(mk_mode){ ro_line(14,446,2,t,48,TXT); return; }
  ro_line(14,446,2,t,28,TXT);
  if(cur<NBANDS){ const char*h=bf<b->f0?"BELOW BAND: SHORTEN":bf>b->f1?"ABOVE BAND: LENGTHEN":"IN BAND"; int n=0; while(h[n])n++; char p[24]; int k=0; while(k<20-n) p[k++]=' '; for(int j=0;j<n;j++) p[k++]=h[j]; p[k]=0;
    gfx_text(350,446,p,2,(bf<b->f0||bf>b->f1)?WARN:ACC,BG); }
  else ro_line(350,446,2,"",20,TXT); }
static void chart(void){ gfx_fill(10,CY,590,CH+2,BG); tr_on=0; tkx=-1; 
  if(!live){ gfx_text(40,200,fault?fault:"STOPPED",3,WARN,BG); gfx_text(40,240,"PRESS BACK, THEN OPEN THE BAND AGAIN",2,TXT,BG); return; }
  if(!have_data){ gfx_text(40,200,"MEASURING...",3,TXT,BG); return; }
  int v=bst[cur].view;
  if(v==1){ chart_smith(0); return; }
  if(v==4){ chart_lv(0); return; }
  if(v==0){ swr_ph=CH-50; chart_swr(0); return; }
  if(v==2){ swr_ph=150; chart_swr(0); tr_on=3; wf_y0=CY+10+150+40; wf_y1=CY+CH-4; }
  else { swr_ph=CH-50; { const band_t*b=B(cur); int pw=CW-70; se0=WFX+(int)((float)(pw-2)*(b->f0-sw0)/(sw1-sw0)); se1=WFX+(int)((float)(pw-2)*(b->f1-sw0)/(sw1-sw0)); }
    wf_y0=CY+18; wf_y1=CY+CH-40; char t[24]; char*e=put_mhz(t,sw0); *e=0; int yb=wf_y0+WFR*((wf_y1-wf_y0)/WFR);
    gfx_text(WFX,yb+12,t,2,DIM,BG); e=put_mhz(t,sw1); e=put_s(e," MHZ"); *e=0; gfx_text(WFX+WFW-gfx_textw(t,2),yb+12,t,2,DIM,BG);
    gfx_text(CX,wf_y0,"NOW",2,DIM,BG); tr_on=4; }
  wf_draw_band(); }
static void chart_refresh(void){             /* new sweep, same view: replace only the trace, so nothing blinks */
  int v=bst[cur].view;
  if(v==0&&tr_on==1) chart_swr(1); else if(v==1&&tr_on==2) chart_smith(1); else if(v==4&&tr_on==5) chart_lv(1);
  else if(v==2&&tr_on==3){ chart_swr(1); tr_on=3; wf_draw_band(); } else if(v==3&&tr_on==4) wf_draw_band(); else chart(); }
static void band_header(void){ const band_t*b=B(cur); char t[40]; bstate_t*s=&bst[cur]; int k=cal_src();
  gfx_fill(0,0,LCD_W,46,BG); gfx_text(10,8,b->name,4,ACC,BG);
  char*e=put_mhz(t,b->f0); e=put_s(e," - "); e=put_mhz(e,b->f1); e=put_s(e," MHZ"); *e=0; gfx_text(250,6,t,2,TXT,BG);
  if(!live) gfx_text(250,26,"SIGNAL OFF",2,WARN,BG);
  else if(meas_err) gfx_text(250,26,"SOME POINTS DID NOT LOCK",2,WARN,BG);
  else gfx_text(250,26,k==cur?"LIVE - CALIBRATED":k>=0?"LIVE - USES THE FULL CAL":"LIVE - NOT CALIBRATED (RAW)",2,k>=0?ACC:WARN,BG);
  const char*c=s->saved?"CAL: SAVED":s->cal_done?"CAL: NOT SAVED":k>=0?"CAL: FULL":"CAL: NONE"; gfx_text(LCD_W-10-gfx_textw(c,2),6,c,2,s->saved?ACC:DIM,BG); }
static void sweep_new(void){ sw_i=0; have_data=0; sw_new=1; sw_t0=MS; wf_n=0; wf_head=0; wf_sel=0; meas_err=0; for(int i=0;i<NPT;i++) h_ok[i]=0; }
static void band_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); band_header(); sweep_range(cur); ro_dirty=1; sweep_new(); chart(); readout(); for(int i=0;i<6;i++) side_item(i); }
static const char*const cal_msg[5]={"","1/4 OPEN ON TX, RX EMPTY - OK","2/4 SHORT ON TX - OK","3/4 50 OHM LOAD ON TX - OK","4/4 CABLE TX-RX. RIGHT: SKIP"};
/* ---------- storage: a record per band (0..NBANDS), 39 = settings ---------- */
#define SET_ID 39
#define SET_MAGIC 0x4A534556u
typedef struct { uint32_t sw0, sw1; uint8_t npt, view, swr_i, smith_i, cal, thru, pad[2]; cal_t c; } rec_t;
_Static_assert(sizeof(rec_t)<=STORE_LEN&&!(sizeof(rec_t)&3),"record too long");
typedef struct { uint32_t magic; uint8_t region, wide, avg, fast; } set_t;
static union { rec_t r; struct { Cx piece[C_N][101]; uint32_t spare[4]; } old; } io;       /* one at a time */
static void band_load(int i){               /* take the stored record if it was made for exactly this sweep range */
  bst[i].cal_done=bst[i].thru=bst[i].saved=0;
  uint32_t a,z; range_of(i,&a,&z);
  if(!store_read((unsigned)i,&io.r,sizeof io.r)||io.r.npt!=NPT||io.r.sw0!=a||io.r.sw1!=z) return;
  bst[i].view=io.r.view<5?io.r.view:0; bst[i].swr_i=io.r.swr_i&3; bst[i].smith_i=io.r.smith_i<3?io.r.smith_i:0; bst[i].cal_done=io.r.cal?1:0; bst[i].thru=io.r.thru?1:0; bst[i].saved=1;
  if(io.r.cal) for(int k=0;k<C_N;k++) for(int p=0;p<NPT;p++) calv[i][k][p]=io.r.c[k][p]; }
static void bands_load(void){ for(int i=0;i<NBANDS;i++) band_load(i);
  uint32_t a,z;                             /* the calibration of v0.3.51 to v0.3.56 counts as FULL until there is a new one. Its points were rounded to whole MHz */
  if(bst[B_FULL].cal_done||store_has(B_FULL)||!store_old((uint32_t*)(void*)&io.old,sizeof io.old/4u,&a,&z)||a!=25u||z!=5950u) return;
  for(int c=0;c<C_N;c++) for(int p=0;p<NPT;p++){ uint32_t f=pt_in(FMIN,FMAX,p); int k=p; 
    #define OLD_F(q) ((25u+(5925u*(uint32_t)(q)+50u)/100u)*1000u)
    while(k&&OLD_F(k)>f) k--; while(k<NPT-2&&OLD_F(k+1)<=f) k++; if(k>NPT-2) k=NPT-2;
    float t=(float)((int32_t)f-(int32_t)OLD_F(k))/(float)(OLD_F(k+1)-OLD_F(k)); Cx u=io.old.piece[c][k], v=io.old.piece[c][k+1];
    calv[B_FULL][c][p]=cx(u.re+(v.re-u.re)*t,u.im+(v.im-u.im)*t); }
  bst[B_FULL].cal_done=bst[B_FULL].thru=1; }
static int band_save(int i){                /* 0 = written and verified */
  uint32_t a,z; range_of(i,&a,&z); io.r.sw0=a; io.r.sw1=z; io.r.npt=NPT; io.r.view=bst[i].view; io.r.swr_i=bst[i].swr_i; io.r.smith_i=bst[i].smith_i; io.r.cal=bst[i].cal_done; io.r.thru=bst[i].thru; io.r.pad[0]=io.r.pad[1]=0;
  for(int k=0;k<C_N;k++) for(int p=0;p<NPT;p++) io.r.c[k][p]=bst[i].cal_done?calv[i][k][p]:cx(0.f,0.f);
  return store_write((unsigned)i,&io.r,sizeof io.r); }
static void set_save(void){ set_t s={SET_MAGIC,(uint8_t)region,(uint8_t)wide,(uint8_t)avg_i,(uint8_t)fast}; (void)store_write(SET_ID,&s,sizeof s); }
static void set_load(void){ set_t s; if(!store_read(SET_ID,&s,sizeof s)||s.magic!=SET_MAGIC) return;
  region=s.region<NREGION?s.region:0; wide=s.wide?1:0; avg_i=s.avg<3?s.avg:0; fast=s.fast?1:0; if(fast) avg_i=0; }
/* ---------- calibration steps ---------- */
static Cx leak_n[NPT], leak_g[NPT], leak_r[NPT]; static float leak_d[NPT], leak_t[NPT]; static Cx sum_a[NPT], sum_b[NPT];
#define CAL_N (fast?6:3)
/* What arrives at RX with nothing on it: t = floor + leak x g, g being the reflection. Three pieces give both, by least
   squares. Measured on 2026-12-30 over 25 to 5950 MHz: this takes the leakage down to the noise. If the pieces do not
   agree, something was on RX and nothing is corrected. Returns 1 if it was good. */
static int leak_find(void){ float rest=0.f, all=0.f;
  for(int i=0;i<NPT;i++){ Cx g=leak_g[i], r=leak_r[i], n=leak_n[i]; float d=leak_d[i]-pow2(g)/3.f; Cx l=sub(n,mul(r,cx(g.re/3.f,-g.im/3.f)));
    l=d>1e-6f?cx(l.re/d,l.im/d):cx(0.f,0.f); Cx f=sub(r,mul(l,g)); f=cx(f.re/3.f,f.im/3.f); tmpc[C_LEAK][i]=l; tmpc[C_FLOOR][i]=f;
    rest+=leak_t[i]-(f.re*r.re+f.im*r.im)-(l.re*n.re+l.im*n.im); all+=leak_d[i]; }
  if(rest<3e-5f*all) return 1;              /* -45 dB */
  for(int i=0;i<NPT;i++) tmpc[C_LEAK][i]=tmpc[C_FLOOR][i]=cx(0.f,0.f);
  return 0; }
static void cal_off(const char*m,uint16_t c){ cal_step=cal_pass=0; gfx_fill(0,49,600,3,BG); sweep_new(); chart(); toast(m,c); }
static void cal_finish(int thru){ bstate_t*s=&bst[cur];
  for(int k=0;k<C_N;k++) for(int p=0;p<NPT;p++) calv[cur][k][p]=k==C_THRU&&!thru?cx(1.f,0.f):tmpc[k][p];
  s->cal_done=1; s->thru=(uint8_t)thru; s->saved=0;
  cal_off("CAL DONE - PRESS SAVE TO KEEP",ACC); band_header(); if(focus!=4){ int o=focus; focus=4; side_item(o); side_item(4); } }
static void cal_piece(void){                 /* all sweeps of this piece are in */
  int s=cal_step-1, odd=0; float n=1.f/(float)CAL_N;
  for(int i=0;i<NPT;i++){ sum_a[i]=cx(sum_a[i].re*n,sum_a[i].im*n); sum_b[i]=cx(sum_b[i].re*n,sum_b[i].im*n); Cx m=sum_a[i];
    if(s==C_OPEN) odd+=pow2(m)<0.01f; if(s==C_SHORT) odd+=pow2(sub(m,tmpc[C_OPEN][i]))<0.1f;
    if(s==C_LOAD) odd+=pow2(sub(m,tmpc[C_OPEN][i]))<0.03f||pow2(sub(m,tmpc[C_SHORT][i]))<0.03f; if(s==C_THRU) odd+=pow2(sum_b[i])<0.003f; }
  if(odd>NPT/4){ toast("WRONG OR LOOSE PIECE? THEN OK",WARN); return; }
  if(s==C_THRU){ for(int i=0;i<NPT;i++) tmpc[C_THRU][i]=sub(sub(sum_b[i],tmpc[C_FLOOR][i]),mul(tmpc[C_LEAK][i],sum_a[i])); cal_finish(1); return; }
  if(!s) for(int i=0;i<NPT;i++){ leak_n[i]=leak_g[i]=leak_r[i]=cx(0.f,0.f); leak_d[i]=leak_t[i]=0.f; }
  for(int i=0;i<NPT;i++){ Cx a=sum_a[i], o=sum_b[i]; tmpc[s][i]=a; leak_n[i]=add(leak_n[i],mul(o,cx(a.re,-a.im))); leak_g[i]=add(leak_g[i],a); leak_r[i]=add(leak_r[i],o); leak_d[i]+=pow2(a); leak_t[i]+=pow2(o); }
  if(s==C_LOAD&&!leak_find()) usb_send_text("CAL: RX was not empty, so its leakage is not corrected\r\n");
  cal_step++; toast(cal_msg[cal_step],FOCUS); }
static void cal_go(void){ cal_pass=1; sw_i=0; for(int i=0;i<NPT;i++) sum_a[i]=sum_b[i]=cx(0.f,0.f);
  toast(cal_step==1?"MEASURING OPEN...":cal_step==2?"MEASURING SHORT...":cal_step==3?"MEASURING LOAD...":"MEASURING CABLE...",TXT); }
static void cal_point(void){ Cx a,b; int n=CAL_N;
  if(vna_point(pt_khz(sw_i),1,!fast,&a,&b)){ cal_pass=0; gfx_fill(0,49,600,3,BG); toast("A POINT DID NOT LOCK. OK: AGAIN",WARN); return; }
  sum_a[sw_i]=add(sum_a[sw_i],a); sum_b[sw_i]=add(sum_b[sw_i],b);
  if(++sw_i<NPT){ if(!(sw_i%10)) gfx_fill(0,49,600*((cal_pass-1)*NPT+sw_i)/(n*NPT),3,FOCUS); return; }
  sw_i=0; if(++cal_pass<=n) return;
  cal_pass=0; gfx_fill(0,49,600,3,BG); cal_piece(); }
/* ---------- menu ---------- */
#define NMENU 7
static const char*const menu_lbl[NMENU]={"","CLEAR SAVED CALS","USB UPDATE","","","ABOUT","BACK"};
static rect_t menu_rect(int i){ if(i==NMENU-1){ rect_t r={10,266,780,62}; return r; } rect_t r={(int16_t)(10+(i%2)*395),(int16_t)(56+(i/2)*70),385,62}; return r; }
static void menu_item(int i){ char t[40]; const char*l=menu_lbl[i]; 
  if(i==4) l=fast?"SWEEP: FAST":avg_i==0?"SWEEP: NORMAL":avg_i==1?"SWEEP: AVERAGE 2X":"SWEEP: AVERAGE 4X"; if(i==0){ char*e=put_s(t,"REGION: "); e=put_s(e,region_name[region]); *e=0; l=t; } if(i==3) l=wide?"MARGIN: WIDE":"MARGIN: NORMAL"; button(menu_rect(i),l,0,2,i==focus,0); }
static void menu_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"MENU",4,ACC,BG); for(int i=0;i<NMENU;i++) menu_item(i); }
static void upd_item(int i){ rect_t r={(int16_t)(10+i*395),336,385,62}; button(r,i?"YES, RESTART":"NO, GO BACK",0,2,i==focus,0); }
static void upd_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"USB UPDATE",4,ACC,BG);
  gfx_text(14,100,"THE VNA6 RESTARTS AND SHOWS A USB DRIVE.",2,TXT,BG); gfx_text(14,130,"DROP THE NEW .BIN FILE ON IT.",2,TXT,BG);
  gfx_text(14,160,"SAVED CALIBRATIONS AND SETTINGS ARE KEPT.",2,TXT,BG); gfx_text(14,220,"ALSO: HOLD THE TOP BUTTON AT POWER-ON",2,DIM,BG); upd_item(0); upd_item(1); }
/* ---------- custom frequency ---------- */
static char fld[2][10]; static int fsel;
static const char*const key_lbl[16]={"1","2","3","DEL","4","5","6","CLR","7","8","9","NEXT",".","0","GO","BACK"};
static rect_t key_rect(int i){ rect_t r={(int16_t)(330+(i%4)*116),(int16_t)(60+(i/4)*102),108,94}; return r; }
static void fld_draw(void){ for(int f=0;f<(kp?1:2);f++){ int y=90+f*150; gfx_text(14,y-30,kp?"FOX MHZ":f?"STOP MHZ":"START MHZ",3,DIM,BG);
    gfx_fill(10,y,300,64,PANEL); gfx_frame(10,y,300,64,f==fsel?4:2,f==fsel?ACC:EDGE); gfx_text(22,y+16,fld[f],4,TXT,PANEL); } }
static void custom_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,kp?"FOX HUNT FREQUENCY":"CUSTOM FREQUENCY",3,ACC,BG); gfx_text(14,400,kp?"25 TO 5925 MHZ":"25 TO 5950 MHZ",2,DIM,BG); fld_draw();
  for(int i=0;i<16;i++) button(key_rect(i),key_lbl[i],0,3,i==focus,0); }
static int parse_khz(const char*s,uint32_t*out){ uint32_t ip=0,fp=0,fd=0; int dot=0,n=0;
  for(;*s;s++,n++){ if(*s=='.'){ if(dot)return 0; dot=1; } else if(dot){ if(fd<3){fp=fp*10+(*s-'0');fd++;} } else { ip=ip*10+(*s-'0'); if(ip>7000)return 0; } }
  if(!n) return 0; while(fd<3){fp*=10;fd++;} *out=ip*1000+fp; return 1; }
/* ---------- cable tester: length / velocity factor / impedance from a 1-23 MHz sweep, loss on a calibrated band ---------- */
static void go(int s,int f);
#include "sigint.inc"
static int nitems(void){ return screen==S_SINT?6+(int)sg_shown():screen==S_FOX||screen==S_BAND?6:screen==S_GRID?NPG+4:screen==S_MENU?NMENU:screen==S_GROUP?3:screen==S_UPDATE?2:screen==S_CUSTOM?16:0; }
static void item_draw(int i){ if(screen==S_GRID) grid_item(i); else if(screen==S_SINT){ if(i<6) sg_side(i); else sg_rows(); } else if(screen==S_FOX) fx_side(i); else if(screen==S_BAND) side_item(i);
  else if(screen==S_MENU) menu_item(i); else if(screen==S_GROUP) grp_item(i); else if(screen==S_UPDATE) upd_item(i); else if(screen==S_CUSTOM) button(key_rect(i),key_lbl[i],0,3,i==focus,0); }
static void go(int s,int f){ screen=s; focus=f; cal_step=cal_pass=0; mk_mode=0; live=0; fault=0;
  int want=s==S_BAND?1:s==S_SINT||s==S_FOX?2:0;
  if(vna_is_open()&&vna_is_open()!=want) vna_close("left the screen");
  if(want&&!vna_open(want==2)){ fault="HARDWARE FAULT"; if(want==2){ screen=S_GRID; focus=NPG+2; want=0; } }
  live=want&&vna_is_open()==want;
  if(screen==S_GRID){ grid_draw(); if(fault) toast("RECEIVER FAULT. SEE THE TERMINAL",WARN); } else if(s==S_BAND) band_draw(); else if(s==S_MENU) menu_draw(); else if(s==S_GROUP) grp_draw(); else if(s==S_SINT) sg_draw(); else if(s==S_FOX) fx_draw(); else if(s==S_UPDATE) upd_draw(); else if(s==S_CUSTOM) custom_draw(); }
static void home_at(int pad){ int p=grid_pos(pad); go(S_GRID,p>=0?p:NPG+1); }
static void open_band(int i){ cur=i; go(S_BAND,0); }
static void activate(int i){ bstate_t*s=&bst[cur];
  if(screen==S_GRID){
    if(i<NPG){ int k=page_list[pg][i]; if(k==P_SINT) sg_enter(); else if(k==P_MESH) go(S_GROUP,0); else open_band(k); return; }
    int j=i-NPG;
    if(j==0||j==3){ pg^=1; go(S_GRID,NPG+j); }                        /* < and > flip the page; focus stays on the arrow */
    else if(j==1){ kp=0; fld[0][0]=fld[1][0]=0; fsel=0; go(S_CUSTOM,0); }
    else go(S_MENU,0);
    return; }
  if(screen==S_SINT){ sg_press(i); return; }
  if(screen==S_FOX){ fx_press(i); return; }
  if(screen==S_GROUP){ if(i<2) open_band(B_MUS+i); else home_at(P_MESH); return; }
  if(screen==S_UPDATE){ if(i) dfu_request(0); else go(S_MENU,2); return; }
  if(screen==S_BAND){
    if(i==0){ s->view=(uint8_t)((s->view+1)%5); wf_sel=0; chart(); readout(); side_item(0); side_item(1); }
    else if(i==1){ if(s->view==4) return; if(s->view==1) s->smith_i=(uint8_t)((s->smith_i+1)%3); else s->swr_i=(uint8_t)((s->swr_i+1)%4); chart(); side_item(1); }
    else if(i==2){
      if(!live||!calok()||!have_data){ toast("CALIBRATE FIRST, THEN THE MARKER",WARN); return; }
      mk_mode=(mk_mode+1)%3; wf_sel=0;
      if(mk_mode==1){ float mv=1e9f; for(int k=0;k<NPT;k++){ float v=swr_at(k); if(v<mv){mv=v;mk_i=k;} } }       /* starts on the best point */
      side_item(2); chart(); readout(); }
    else if(i==3){ if(!live){ toast("NO SIGNAL. GO BACK AND TRY AGAIN",WARN); return; } mk_mode=0; side_item(2); cal_step=1; toast(cal_msg[1],FOCUS); }
    else if(i==4){
      static int armed, armed_band; static uint32_t at; if(MS-at>6000u) armed=0;
      if(s->saved&&!(armed&&armed_band==cur)){ armed=1; armed_band=cur; at=MS; toast("SAVED. PRESS AGAIN TO CLEAR IT",WARN); return; }
      if(s->saved){ armed=0; int e=store_write((unsigned)cur,"",0);
        if(!e){ s->saved=s->cal_done=s->thru=0; mk_mode=0; side_item(2); sweep_new(); band_header(); chart(); } toast(e?"CLEAR FAILED":"CAL FOR THIS BAND CLEARED",e?WARN:ACC); return; }
      armed=0; int e=band_save(cur); s->saved=!e; band_header(); sw_new=1;
      if(e){ char t[32]; char*q=put_s(t,"SAVE FAILED - CODE "); q=put_u(q,(uint32_t)e); *q=0; toast(t,WARN); }
      else toast(s->cal_done?"SAVED - KEPT AFTER POWER OFF":"SAVED VIEW - NO CAL YET",ACC); }
    else if(cur==B_MUS||cur==B_MEU) go(S_GROUP,cur-B_MUS);
    else home_at(cur<NBANDS?cur:-99);
    return; }
  if(screen==S_MENU){ if(i==NMENU-1){ go(S_GRID,NPG+2); return; }
    gfx_fill(10,400,780,74,BG);
    if(i==0){ region=(region+1)%NREGION; bands_load(); set_save();    /* a cal only fits the range it was made for; saved ones for the new edges come back */
      menu_item(0); gfx_text(14,426,region?"EU BAND EDGES IN USE":"US BAND EDGES IN USE",3,ACC,BG); }
    else if(i==3){ wide=!wide; bands_load(); set_save(); menu_item(3);
      gfx_text(14,412,wide?"WIDE MARGIN: SEES FURTHER OFF-BAND":"NORMAL MARGIN",3,ACC,BG); gfx_text(14,446,"SWEEP RANGES CHANGED - CALIBRATE BANDS AGAIN IF NEEDED",2,TXT,BG); }
    else if(i==2) go(S_UPDATE,0);
    else if(i==4){ if(fast){ fast=0; avg_i=0; } else if(avg_i==0) avg_i=1; else if(avg_i==1) avg_i=2; else { avg_i=0; fast=1; }
      set_save(); menu_item(4); gfx_text(14,426,fast?"QUICKEST, A LITTLE MORE NOISE":avg_i?"STEADIER TRACE, SLOWER SWEEP":"LONGER READINGS, LESS NOISE",3,ACC,BG); }
    else if(i==1){ static int armed; static uint32_t at; int n=0; for(int k=0;k<=NBANDS;k++) n+=store_has((unsigned)k);
      if(!armed||MS-at>6000u){ armed=1; at=MS; char t[40]; char*q=put_u(t,(uint32_t)n); q=put_s(q," SAVED - PRESS AGAIN TO CLEAR ALL"); *q=0; gfx_text(14,426,t,3,WARN,BG); return; }
      armed=0; int e=0;
      for(int k=0;k<=NBANDS;k++) if(store_has((unsigned)k)) e|=store_write((unsigned)k,"",0);
      for(int k=0;k<=NBANDS;k++) bst[k].cal_done=bst[k].thru=bst[k].saved=0;
      gfx_text(14,426,e?"CLEAR FAILED":"ALL CALIBRATIONS CLEARED",3,e?WARN:ACC,BG); }
    else { gfx_text(14,412,"JOAT SDR " VERSION " FOR THE HTOOL VNA6",3,ACC,BG); gfx_text(14,446,"J0AT.COM   GPL-3.0   NO WARRANTY   NOT MADE BY HTOOL",2,TXT,BG); }
    return; }
  /* keypad */
  char*f=fld[fsel]; int n=0; while(f[n])n++; const char*k=key_lbl[i];
  if(i==3){ if(n)f[n-1]=0; } else if(i==7){ f[0]=0; } else if(i==11){ if(!kp) fsel^=1; }
  else if(i==15){ if(kp){ if(fx_f) fx_go(fx_f,(int)fx_wide); else go(S_SINT,4); } else go(S_GRID,NPG+1); return; }
  else if(i==14&&kp){ uint32_t a; if(parse_khz(fld[0],&a)&&a>=25000u&&a<=5925000u){ fx_go(a,a>=1000000u); return; }
    gfx_fill(10,420,310,50,BG); gfx_text(14,430,"CHECK THE NUMBER",2,WARN,BG); return; }
  else if(i==14){ uint32_t a,b; if(parse_khz(fld[0],&a)&&parse_khz(fld[1],&b)&&a>=FMIN&&b<=FMAX&&a+100u<=b){ custom.f0=a; custom.f1=b; bst[NBANDS]=(bstate_t){0,SWR_DEFAULT,0,0,0,0}; band_load(NBANDS); open_band(NBANDS); return; }
    gfx_fill(10,420,310,50,BG); gfx_text(14,430,"CHECK START/STOP",2,WARN,BG); return; }
  else if(n<8){ f[n]=k[0]; f[n+1]=0; }
  fld_draw(); }
static void back(void){
  if(screen==S_GRID){ if(pg){ pg=0; go(S_GRID,0); } else if(focus){ int o=focus; focus=0; grid_item(o); grid_item(0); } }
  else if(screen==S_CUSTOM) activate(15);
  else if(screen==S_UPDATE) activate(0);
  else if(screen==S_BAND&&mk_mode==1){ mk_mode=0; side_item(2); chart(); readout(); }
  else if(screen!=S_SPLASH) activate(nitems()>6&&screen==S_SINT?5:nitems()-1); }
static uint32_t splash_at;
static void ui_home(void){ pg=0; go(S_GRID,0); }
void ui_event(int ev){
  if(screen==S_SPLASH){ ui_home(); return; }
  if(screen==S_BAND&&cal_step){               /* the calibration owns the buttons */
    if(ev==EV_BACK) cal_off("CAL CANCELLED",WARN);
    else if(cal_pass) return;
    else if(ev==EV_RIGHT&&cal_step==4) cal_finish(0);
    else if(ev==EV_OK) cal_go();
    return; }
  if(ev==EV_BACK){ back(); return; }
  if(screen==S_BAND&&mk_mode==1&&focus==2&&have_data&&(ev==EV_LEFT||ev==EV_RIGHT)){     /* step the marker while MARKER: < > is selected */
    mk_i+=ev==EV_LEFT?-1:1; if(mk_i<0)mk_i=0; if(mk_i>NPT-1)mk_i=NPT-1; chart_refresh(); readout(); return; }
  int n=nitems(), old=focus; if(focus>=n) focus=0;
  if(ev==EV_LEFT) focus=(focus+n-1)%n; else if(ev==EV_RIGHT) focus=(focus+1)%n;
  else if(ev==EV_OK){ activate(focus); return; }
  if(old!=focus){ item_draw(old); item_draw(focus); } }
static int dump_row, dump_kind;
static void dump_step(void);
static void band_step(void){
  if(cal_pass){ cal_point(); return; }
  if(cal_step) return;                        /* waiting for a piece: the signal stays on, nothing is measured */
  Cx a=cx(0.f,0.f), b=cx(0.f,0.f); int n=1<<avg_i, rx=bst[cur].view==4||dump_kind, bad=0;
  for(int k=0;k<n&&!bad;k++){ Cx p,q=cx(0.f,0.f); bad=vna_point(pt_khz(sw_i),rx,!fast,&p,&q); if(!bad){ a=add(a,p); b=add(b,q); } }
  gap[sw_i]=(uint8_t)bad;
  if(!bad){ r_a[sw_i]=cx(a.re/(float)n,a.im/(float)n); r_b[sw_i]=cx(b.re/(float)n,b.im/(float)n); apply_cal(sw_i,rx); }
  else if(sw_i){ g_re[sw_i]=g_re[sw_i-1]; g_im[sw_i]=g_im[sw_i-1]; h21[sw_i]=h21[sw_i-1]; }       /* a gap repeats its neighbour */
  if(++sw_i<NPT) return;
  sw_i=0; int miss=0; for(int i=0;i<NPT;i++) miss+=gap[i]!=0;
  if((miss!=0)!=meas_err){ meas_err=miss!=0; band_header(); }
  if(miss==NPT){ fault="NO LOCK OR NO SIGNAL INSIDE"; vna_close("no point could be measured"); live=0; band_header(); chart(); readout(); return; }
  have_data=1; { uint8_t v[NPT]; for(int i=0;i<NPT;i++){ float q=swr_at(i)*20.f; v[i]=(uint8_t)(q>255.f?255.f:q); } wf_push(v,NPT); if(wf_sel) wf_sel++; if(wf_sel>=WFR) wf_sel=WFR-1; }
  chart_refresh(); readout(); if(dump_kind==1||dump_kind==2) { dump_kind+=2; dump_row=0; }
  uint32_t t=MS; if(!sw_new){ sw_ms=t-sw_t0; char q[20]; char*e=put_s(q,"SWEEP "); e=put_fix2(e,(float)sw_ms/1000.f); e=put_s(e," S"); *e=0; gfx_fill(LCD_W-190,26,180,16,BG); gfx_text(LCD_W-10-gfx_textw(q,2),26,q,2,DIM,BG); }
  sw_new=0; sw_t0=t; }
void ui_step(void){
  if(screen==S_SPLASH){ if(MS-splash_at>2500u) ui_home(); return; }
  if(dump_kind>2) dump_step();
  if(!live) return;
  if(screen==S_BAND) band_step(); else sg_poll(); }
void ui_stopped(void){ if(!live) return; live=0; cal_step=cal_pass=0; mk_mode=0; if(screen==S_BAND){ band_header(); chart(); toast("SIGNAL OFF",WARN); side_item(2); } else home_at(P_SINT); }
void ui_start(void){                          /* the panel is ready; also after LCD:HOME */
  static int once; if(!once){ custom=(band_t){"CUSTOM","",144000,148000}; fast=1; tkx=-1; swr_ph=CH-50; }
  if(vna_is_open()) vna_close("home screen");
  if(!once){ once=1; for(int i=0;i<=NBANDS;i++) bst[i].swr_i=SWR_DEFAULT; set_load(); bands_load(); }
  live=0; screen=S_SPLASH; splash_at=MS; splash(); }
/* ---------- terminal ---------- */
static int same(const char*a,const char*b){ while(*a&&*a==*b){ a++; b++; } return *a==*b; }
static int num(const char**s,unsigned*n){ unsigned k=0; for(*n=0;**s>='0'&&**s<='9'&&k<5u;(*s)++,k++) *n=*n*10u+(unsigned)(**s-'0'); return k>0u; }
static char* put_5(char*p,float a){ if(a<0.f){ *p++='-'; a=-a; } if(a>999.f) a=999.f; unsigned n=(unsigned)(a*100000.f+0.5f), d=10000u; p=put_u(p,n/100000u); *p++='.'; for(n%=100000u;d;d/=10u) *p++=(char)('0'+n/d%10u); return p; }
static void dump_step(void){ char t[120]; char*e=t; static uint32_t at; if(MS-at<3u) return; at=MS;     /* a line every 3 ms: the USB queue drops lines when it is full */
  if(!dump_row){ usb_send_text(dump_kind==4?"DATA MHZ RAW-REFLECTION RE IM RAW-RX RE IM\r\n":calok()?"! calibrated\r\n# MHZ S RI R 50\r\n":"! NOT calibrated\r\n# MHZ S RI R 50\r\n"); dump_row=1; return; }
  if(dump_row>NPT){ e=put_s(e,"VNA END sweep "); e=put_u(e,sw_ms); e=put_s(e," ms\r\n"); *e=0; usb_send_text(t); dump_kind=0; return; }
  int i=dump_row++-1; if(gap[i]) return;
  uint32_t f=pt_khz(i); e=put_u(e,f/1000u); *e++='.'; *e++=(char)('0'+f/100u%10u); *e++=(char)('0'+f/10u%10u); *e++=(char)('0'+f%10u);
  float v[4]={dump_kind==4?r_a[i].re:g_re[i],dump_kind==4?r_a[i].im:g_im[i],dump_kind==4?r_b[i].re:h21[i].re,dump_kind==4?r_b[i].im:h21[i].im};
  for(int k=0;k<4;k++){ *e++=' '; e=put_5(e,v[k]); }
  if(dump_kind==3) e=put_s(e," 0 0 0 0");
  e=put_s(e,"\r\n"); *e=0; usb_send_text(t); }
int vna_command(const char*s){                /* what follows "VNA" */
  if(!screen_is_vna()){ usb_send_text("VNA: the screen is not ready. Send LCD:HOME first\r\n"); return 1; }
  int on=screen==S_BAND&&live;
  if(same(s,":S2P")||same(s,":DATA")){ if(!on) usb_send_text("VNA: open a band first\r\n"); else if(!dump_kind){ dump_kind=s[1]=='D'?2:1; if(!cal_step) sw_i=0; } return 1; }
  if(same(s,":TIME")){ char t[100]; char*e=put_s(t,"VNA TIME sweep "); unsigned m, w=vna_worst_lock(&m); e=put_u(e,sw_ms); e=put_s(e," ms, slowest lock "); e=put_u(e,w); e=put_s(e," ms, missed "); e=put_u(e,m); e=put_s(e,"\r\n"); *e=0; usb_send_text(t); return 1; }
  if(same(s,":VIEW")){ if(on&&!cal_step) activate(0); return 1; }
  if(same(s,":CAL")){ if(!on) usb_send_text("VNA: open a band first\r\n"); else if(cal_step) ui_event(EV_OK); else activate(3); return 1; }
  if(same(s,":FAST")||same(s,":FINE")){ fast=s[2]=='A'; avg_i=0; set_save(); if(screen==S_MENU) menu_item(4); usb_send_text("OK\r\n"); return 1; }
  if(!*s||same(s,":FULL")){ open_band(B_FULL); return 1; }
  unsigned a,b; if(*s++!=':'||!num(&s,&a)||*s++!=':'||!num(&s,&b)||*s) return 0;
  if(a<25u||b>5950u||a>=b){ usb_send_text("VNA: use 25 to 5950 MHz, like VNA:800:1000\r\n"); return 1; }
  custom.f0=a*1000u; custom.f1=b*1000u; bst[NBANDS]=(bstate_t){0,SWR_DEFAULT,0,0,0,0}; band_load(NBANDS); open_band(NBANDS); return 1; }
