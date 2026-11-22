/* JoAT SDR UI for NanoVNA-F V3 - preview build: layout + navigation, demo trace data (no RF yet) */
#include "gfx.h"
#include "hal.h"
#include "ui.h"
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
int (*ui_rf_hook)(unsigned khz);          /* test carrier: frequency in kHz, 0 = off; returns 1 if a carrier is now on */
const char *ui_about_text;
void (*ui_diag_hook)(void);                /* Menu > About: full-screen hardware diagnostics */
const char *(*ui_rfdrv_hook)(int press);  /* Menu slot 5: RF driver override; returns the button label */
static int rf_on;
int ui_rx_mode;                           /* receiver test: the board code draws the chart area; SCALE button = gain select */
typedef struct { const char*name; const char*sub; uint32_t f0,f1; } band_t;   /* kHz */
#define RFID0 25                             /* bands 25..27 = the RFID / NFC group */
#define MESH0 30                             /* bands 30, 31 = MESH US / MESH EU, the same in both regions */
#define NBANDS 32                            /* 0..24 original pads, 25..27 RFID, 28 VHF, 29 UHF, 30..31 mesh; NBANDS = custom range */
#define NREGION 2
static int region;            /* 0 = US (ITU region 2), 1 = EU (IARU region 1 general plan; some countries differ) */
static const char*region_name[NREGION]={"US","EU"};
static const band_t bands_r[NREGION][NBANDS]={
 {
 {"160M","1.8-2.0",1800,2000},{"80M","3.5-4.0",3500,4000},{"60M","5.3-5.4",5250,5450},{"40M","7.0-7.3",7000,7300},{"30M","10.1-10.15",10100,10150},
 {"20M","14.0-14.35",14000,14350},{"17M","18.07-18.17",18068,18168},{"15M","21.0-21.45",21000,21450},{"12M","24.89-24.99",24890,24990},{"CB 11M","26.97-27.41",26965,27405},
 {"10M","28.0-29.7",28000,29700},{"6M","50-54",50000,54000},{"AIRBAND","118-137",118000,137000},{"2M","144-148",144000,148000},{"MARINE","156-162",156000,162025},
 {"315 MHZ","314-316",314000,316000},{"70CM","420-450",420000,450000},{"ISM 433","433-435",433050,434790},{"GMRS/FRS","462-468",462500,467750},{"MESHTASTIC","902-928",902000,928000},
 {"ADS-B","1090",1088000,1092000},{"23CM","1240-1300",1240000,1300000},{"GPS L1","1575.42",1565000,1586000},{"WIFI 2.4G","2.4-2.5 GHZ",2400000,2500000},{"WIFI 5.8G","5.7-5.9 GHZ",5725000,5875000},
 {"LF RFID","125 / 134 KHZ",100,150},{"NFC / HF","13.56 MHZ",13553,13567},{"UHF RFID","902-928 MHZ",902000,928000},
 {"VHF","136-174",136000,174000},{"UHF","400-480",400000,480000},
 {"MESH US","902-928 MHZ",902000,928000},{"MESH EU","863-870 MHZ",863000,870000}},
 {
 {"160M","1.81-2.0",1810,2000},{"80M","3.5-3.8",3500,3800},{"60M","5.35-5.37",5351,5367},{"40M","7.0-7.2",7000,7200},{"30M","10.1-10.15",10100,10150},
 {"20M","14.0-14.35",14000,14350},{"17M","18.07-18.17",18068,18168},{"15M","21.0-21.45",21000,21450},{"12M","24.89-24.99",24890,24990},{"CB 11M","26.97-27.41",26965,27405},
 {"10M","28.0-29.7",28000,29700},{"6M","50-52",50000,52000},{"AIRBAND","118-137",118000,137000},{"2M","144-146",144000,146000},{"MARINE","156-162",156000,162025},
 {"315 MHZ","314-316",314000,316000},{"70CM","430-440",430000,440000},{"ISM 433","433-435",433050,434790},{"PMR446","446.0-446.2",446000,446200},{"MESHTASTIC","863-870",863000,870000},
 {"ADS-B","1090",1088000,1092000},{"23CM","1240-1300",1240000,1300000},{"GPS L1","1575.42",1565000,1586000},{"WIFI 2.4G","2.4-2.5 GHZ",2400000,2500000},{"WIFI 5.8G","5.7-5.9 GHZ",5725000,5875000},
 {"LF RFID","125 / 134 KHZ",100,150},{"NFC / HF","13.56 MHZ",13553,13567},{"UHF RFID","865-868 MHZ",865000,868000},
 {"VHF","136-174",136000,174000},{"UHF","400-480",400000,480000},
 {"MESH US","902-928 MHZ",902000,928000},{"MESH EU","863-870 MHZ",863000,870000}}};
#define bands bands_r[region]
typedef struct { uint8_t view, swr_i, smith_i, cal_done, saved; } bstate_t;
static bstate_t bst[NBANDS+1];
#define SWR_DEFAULT 1   /* 1-3 */
static band_t custom={"CUSTOM","",14000,14350};
enum { S_GRID, S_BAND, S_MENU, S_CUSTOM, S_RFID };
static int screen, focus, cur, cal_step;
static const band_t* B(int i){ return i<NBANDS?&bands[i]:&custom; }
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
static int hit(rect_t r,int x,int y){ return x>=r.x&&x<r.x+r.w&&y>=r.y&&y<r.y+r.h; }
static int ro_dirty;
static void toast(const char*m,uint16_t c){ gfx_fill(10,408,580,62,BG); gfx_text(14,426,m,3,c,BG); ro_dirty=1; }
/* ---------- splash ---------- */
static void logo(const int16_t c[][4],int n,int ox,int oy){
  for(int i=0;i<n;i++) gfx_fill(ox+(c[i][0]+20)/2,oy+(c[i][1]+20)/2,c[i][2]/2,c[i][3]/2,RGB(58,58,58));     /* drop shadow */
  for(int i=0;i<n;i++) gfx_fill(ox+c[i][0]/2,oy+c[i][1]/2,c[i][2]/2,c[i][3]/2,BG);                           /* knock-out */
  for(int i=0;i<n;i++) gfx_fill(ox+c[i][0]/2,oy+c[i][1]/2,(c[i][2]-9)/2,(c[i][3]-9)/2,RGB(255,255,255)); }
static void splash(void){
  gfx_fill(0,0,LCD_W,LCD_H,BG);
  logo(logo_joat,logo_joat_n,72,6); logo(logo_sdr,logo_sdr_n,130,200);
  const char*t="ANTENNA ANALYZER"; gfx_text((LCD_W-gfx_textw(t,3))/2,410,t,3,ACC,BG);
  const char*v="NANOVNA-F V3  -  V1.2"; gfx_text((LCD_W-gfx_textw(v,2))/2,448,v,2,DIM,BG); }
/* ---------- band grid: two pages of pads, then < CUSTOM MENU > along the bottom ---------- */
#define P_RFID (-1)
#define P_MESH (-2)
static const int8_t page_list[2][20]={
  { 13,16,28,29,5,  P_MESH,18,15,17,P_RFID,  23,24,22,20,12,  14,9 },        /* 2M 70CM VHF UHF 20M / MESH GMRS 315 433 RFID / WIFI WIFI GPS ADS-B AIR / MARINE CB */
  { 0,1,2,3,4,  6,7,8,10,11,  21 } };                                   /* 160 80 60 40 30 / 17 15 12 10 6 / 23CM */
static const uint8_t page_n[2]={17,11};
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
    if(k==P_RFID) button(grid_rect(i),"RFID / NFC","LF HF UHF",2,i==focus,bst[RFID0].saved||bst[RFID0+1].saved||bst[RFID0+2].saved);
    else if(k==P_MESH) button(grid_rect(i),"MESHTASTIC","US / EU",2,i==focus,bst[MESH0].saved||bst[MESH0+1].saved);
    else button(grid_rect(i),bands[k].name,bands[k].sub,gfx_textw(bands[k].name,3)<=140?3:2,i==focus,bst[k].saved);
    return; }
  int j=i-NPG; button(grid_rect(i),j==0?"<":j==1?"CUSTOM FREQ":j==2?"MENU":">",0,3,i==focus,0); }
static int grid_pos(int band){               /* finds a band's page and position; sets pg; -1 if not on a page */
  for(int p=0;p<2;p++) for(int i=0;i<page_n[p];i++) if(page_list[p][i]==band){ pg=p; return i; }
  return -1; }
/* ---------- band groups behind one home-screen pad: RFID / NFC (3 bands), Meshtastic (US and EU) ---------- */
static int grp;                               /* 0 = RFID / NFC, 1 = Meshtastic */
static const int8_t grp_first[2]={RFID0,MESH0}, grp_n[2]={3,2}, grp_pad[2]={P_RFID,P_MESH};
static rect_t grp_rect(int i){ int n=grp_n[grp]; if(i<n){ int w=(780-(n-1)*8)/n; rect_t r={(int16_t)(10+i*(w+8)),110,(int16_t)w,200}; return r; } rect_t r={10,418,780,54}; return r; }
static void grp_item(int i){ int k=grp_first[grp]+i; if(i<grp_n[grp]) button(grp_rect(i),bands[k].name,bands[k].sub,3,i==focus,bst[k].saved); else button(grp_rect(i),"BACK",0,3,i==focus,0); }
static void grp_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG);
  if(grp==0){ gfx_text(10,10,"RFID / NFC",3,ACC,BG); gfx_text(10,60,"PICK THE TAG FAMILY YOUR ANTENNA OR COIL IS FOR",2,DIM,BG);
    gfx_text(10,340,"LF IS BELOW THE RATED 1 MHZ RANGE - TREAT READINGS AS A GUIDE",2,DIM,BG); }
  else { gfx_text(10,10,"MESHTASTIC",3,ACC,BG); gfx_text(10,60,"PICK THE FREQUENCY PLAN YOUR NODE USES",2,DIM,BG);
    gfx_text(10,340,"EACH HAS ITS OWN CALIBRATION, WHATEVER THE MENU REGION IS",2,DIM,BG); }
  for(int i=0;i<=grp_n[grp];i++) grp_item(i); }
static int grp_of(int band){ for(int g=0;g<2;g++) if(band>=grp_first[g]&&band<grp_first[g]+grp_n[g]) return g; return -1; }
static int batt_pct(unsigned mv){            /* stock's own voltage-to-level table (0x0802006c), 5 % steps */
  static const uint16_t th[19]={4044,3984,3935,3893,3836,3796,3731,3707,3689,3670,3648,3621,3582,3552,3515,3468,3440,3398,3335};
  for(int i=0;i<19;i++) if(mv>=th[i]) return 100-5*i;
  return 5; }
static void batt_draw(void){                 /* home screen, top right: outline, fill and percent */
  if(!ui_batt_hook) return; unsigned mv=ui_batt_hook(); if(mv<2000u){ gfx_fill(640,8,150,26,BG); return; }      /* no cell / no reading */
  int p=batt_pct(mv); uint16_t c=p<15?WARN:ACC; char t[8]; char*e=put_u(t,(uint32_t)p); *e++='%'; *e=0; int n=(int)(e-t);
  char s[6]; int k=0; while(k<4-n) s[k++]=' '; for(int j=0;j<n;j++) s[k++]=t[j]; s[k]=0;
  gfx_text(686,14,s,2,c,BG); gfx_frame(742,12,40,20,2,TXT); gfx_fill(782,18,4,8,TXT); gfx_fill(745,15,34,14,BG); gfx_fill(745,15,34*p/100,14,c); }
void ui_batt_refresh(void){ if(screen==S_GRID) batt_draw(); }
static void grid_draw(void){
  gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"JOAT SDR",3,ACC,BG);
  { char t[16]; char*e=put_s(t,"REGION "); e=put_s(e,region_name[region]); *e=0; gfx_text(190,14,t,2,BANDC,BG); }
  gfx_fill(330,16,12,12,ACC); gfx_text(350,14,"= SAVED CAL",2,DIM,BG); batt_draw();
  { char t[12]; char*e=put_s(t,"PAGE "); e=put_u(e,(uint32_t)pg+1); e=put_s(e,"/2"); *e=0; gfx_text(520,14,t,2,DIM,BG); }
  for(int i=0;i<NPG+4;i++) grid_item(i); }
/* ---------- band screen ---------- */
#define NPT 51
#ifndef DEMO_POS
#define DEMO_POS 0.4f      /* where the fake antenna resonates, as a fraction of the band */
#endif
static float g_re[NPT], g_im[NPT];          /* what the charts show: corrected reflection (raw if the band has no calibration) */
static float r_re[NPT], r_im[NPT];          /* raw reading of the current sweep */
static float calv[NBANDS+1][3][NPT][2];     /* per band: raw open, short, load at each sweep point */
static int sw_i, have_data, meas_err;
int (*ui_meas_hook)(unsigned khz,float*re,float*im);   /* one raw reflection reading at a frequency; returns 0 if ok */
static const float swr_max[4]={2.f,3.f,5.f,10.f}; static const char*swr_lbl[4]={"SCALE: 1-2","SCALE: 1-3","SCALE: 1-5","SCALE: 1-10"};
static const int smith_zoom[3]={1,2,4}; static const char*smith_lbl[3]={"SCALE: FULL","SCALE: 2X","SCALE: 4X"};
static uint32_t sw0,sw1;      /* swept range, kHz: band plus a margin each side so off-band resonance is visible */
static int bright=5;                          /* Menu > Brightness 1..5 */
void (*ui_bl_hook)(int level); unsigned (*ui_batt_hook)(void);
static int avg_i;                             /* Menu > Average: 0 off, 1 = 2x, 2 = 4x */
static int wide;                             /* Menu > Margin: 0 normal, 1 wide (shows antennas that are far off tune) */
static void sweep_range(int i){ const band_t*b=B(i); sw0=b->f0; sw1=b->f1; if(i>=NBANDS) return;
  uint32_t m=(b->f1-b->f0)/(wide?1:4), c=(b->f0/2+b->f1/2)/(wide?12:50); if(c>m)m=c;
  sw0=b->f0>m+50?b->f0-m:50; sw1=b->f1+m<6300000?b->f1+m:6300000; }
static uint32_t pt_khz(int i){ return sw0+(uint32_t)((float)(sw1-sw0)*i/(NPT-1)+0.5f); }
static int in_band(int i){ uint32_t f=pt_khz(i); return f>=B(cur)->f0&&f<=B(cur)->f1; }
static void demo_sweep(const band_t*b){     /* placeholder data: series R-L-C resonant slightly below band centre */
  float span=(float)(b->f1-b->f0), fc=b->f0+DEMO_POS*span, k=1.4f*fc/span;
  for(int i=0;i<NPT;i++){ float f=(float)pt_khz(i), R=41.f, X=50.f*k*(f/fc-fc/f);
    float dr=R+50.f, den=dr*dr+X*X; g_re[i]=((R-50.f)*dr+X*X)/den; g_im[i]=(X*dr-(R-50.f)*X)/den; } }
static float swr_at(int i){ float m=__builtin_sqrtf(g_re[i]*g_re[i]+g_im[i]*g_im[i]); if(m>0.98f)m=0.98f; return (1.f+m)/(1.f-m); }
static void apply_cal(int i){               /* one-port open/short/load correction with ideal standards */
  float gr=r_re[i], gi=r_im[i]; g_re[i]=gr; g_im[i]=gi;
  if(!bst[cur].cal_done) return;
  const float*O=calv[cur][0][i], *S=calv[cur][1][i], *L=calv[cur][2][i];
  float dr=O[0]-S[0], di=O[1]-S[1], dn=dr*dr+di*di; if(dn<1e-9f) return;
  float ar=O[0]+S[0]-2.f*L[0], ai=O[1]+S[1]-2.f*L[1];
  float esr=(ar*dr+ai*di)/dn, esi=(ai*dr-ar*di)/dn;                                   /* source match  = (O+S-2L)/(O-S) */
  float pr=O[0]-L[0], pi=O[1]-L[1], qr=S[0]-L[0], qi=S[1]-L[1];
  float nr=-2.f*(pr*qr-pi*qi), ni=-2.f*(pr*qi+pi*qr);
  float err=(nr*dr+ni*di)/dn, eri=(ni*dr-nr*di)/dn;                                   /* tracking      = -2(O-L)(S-L)/(O-S) */
  float xr=gr-L[0], xi=gi-L[1];                                                       /* directivity   = L */
  float er2=esr*xr-esi*xi+err, ei2=esr*xi+esi*xr+eri, en=er2*er2+ei2*ei2; if(en<1e-9f) return;
  g_re[i]=(xr*er2+xi*ei2)/en; g_im[i]=(xi*er2-xr*ei2)/en; }
static const char*gain_lbl[4]={"GAIN SEL: 0","GAIN SEL: 1","GAIN SEL: 2","GAIN SEL: 3"};
static int mk_mode, mk_i;                     /* marker: 0 off, 1 move with the buttons, 2 hold; point index */
static rect_t side_rect(int i){ rect_t r={606,(int16_t)(54+i*70),184,64}; return r; }
static void side_item(int i){ bstate_t*s=&bst[cur];
  const char*l=i==0?(s->view?"VIEW: SMITH":"VIEW: SWR"):i==1?(ui_rx_mode?gain_lbl[s->swr_i]:s->view?smith_lbl[s->smith_i]:swr_lbl[s->swr_i]):i==2?(mk_mode==1?"MARKER: < >":mk_mode?"MARKER: HOLD":"MARKER: OFF"):i==3?"CALIBRATE":i==4?"SAVE":"BACK";
  button(side_rect(i),l,0,2,i==focus,0); }
#define CX 20
#define CY 54
#define CW 570
#define CH 346
static int16_t tx[NPT], ty[NPT]; static uint8_t tl[NPT]; static int16_t tmx, tmy, tkx=-1; static int tr_on;   /* the trace that is on the screen now (for erasing) */
static int se0, se1;
static void swr_bg(int x,int y,int w,int h){            /* repaint a piece of the SWR plot background (in-band / out-of-band tint) */
  int px=CX+52, py=CY+10, pw=CW-70, ph=CH-50; if(x<px){ w-=px-x; x=px; } if(y<py){ h-=py-y; y=py; } if(x+w>px+pw) w=px+pw-x; if(y+h>py+ph) h=py+ph-y; if(w<=0||h<=0) return;
  for(int k=0;k<3;k++){ int a=k==0?x:k==1?se0:se1+1, b2=k==0?se0:k==1?se1+1:x+w; if(a<x)a=x; if(b2>x+w)b2=x+w; if(b2>a) gfx_fill(a,y,b2-a,h,k==1?RGB(8,10,14):RGB(22,14,16)); } }
static void chart_swr(int rf){ bstate_t*s=&bst[cur]; const band_t*b=B(cur);
  int px=CX+52, py=CY+10, pw=CW-70, ph=CH-50; float mx=swr_max[s->swr_i]; int div=s->swr_i==3?3:4; char t[24];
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
  int x=px+(pw-2)*mi/(NPT-1); tmx=(int16_t)x; if(bst[cur].cal_done||!ui_meas_hook) gfx_fill(x,py,1,ph,ACC);          /* best-SWR marker only means something once calibrated */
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
static void readout(void){                   /* two fixed-width lines, overwritten in place (no blanking between sweeps) */
  if(ui_rx_mode||(ui_meas_hook&&(!rf_on||!have_data))){ gfx_fill(10,408,580,62,BG); ro_dirty=0; return; }
  if(ro_dirty){ gfx_fill(10,408,580,62,BG); ro_dirty=0; }
  if(ui_meas_hook&&!bst[cur].cal_done){ ro_line(14,412,3,"NOT CALIBRATED",32,WARN); ro_line(14,446,2,"PRESS CALIBRATE FOR ACCURATE SWR AND IMPEDANCE",48,TXT); return; }
  const band_t*b=B(cur); char t[52]; int mi=0; float mv=1e9f;
  for(int i=0;i<NPT;i++){ float v=swr_at(i); if(v<mv){mv=v;mi=i;} }
  { int bi=-1; float bv=1e9f; for(int i=0;i<NPT;i++) if(in_band(i)){ float v=swr_at(i); if(v<bv){bv=v;bi=i;} }
    if(bi>=0&&bv<=mv+0.1f){ mv=bv; mi=bi; } }      /* a flat trace has no real dip outside the band: report the in-band best */
  int ci=(int)((float)(NPT-1)*((b->f0+b->f1)/2-sw0)/(sw1-sw0)+0.5f); char*e; uint32_t bf=pt_khz(mi), q=sw1-sw0>20000?10:1;
  if(mv>=10.f) ro_line(14,412,3,"NO MATCH IN THIS RANGE",32,WARN);
  else { e=put_s(t,"BEST SWR "); e=put_fix2(e,mv); e=put_s(e," AT "); e=put_mhz(e,bf-bf%q); e=put_s(e," MHZ"); *e=0; ro_line(14,412,3,t,32,ACC); }
  int zi=mk_mode?mk_i:ci;
  float gr=g_re[zi], gi=g_im[zi], den=(1.f-gr)*(1.f-gr)+gi*gi, zr=50.f*(1.f-gr*gr-gi*gi)/den, zx=50.f*2.f*gi/den; if(zr<0.f) zr=0.f;
  if(mk_mode){ uint32_t mf=pt_khz(mk_i); e=put_s(t,"MARKER "); e=put_mhz(e,mf-mf%q); e=put_s(e," MHZ  SWR "); e=put_fix2(e,swr_at(mk_i)); e=put_s(e,"  Z "); }
  else if(mv>=10.f){ ro_line(14,446,2,gr>0.5f?"SWR OVER 10: OPEN CIRCUIT OR NOTHING CONNECTED":gr<-0.5f?"SWR OVER 10: LOOKS LIKE A SHORT CIRCUIT":"SWR OVER 10: ANTENNA IS FAR OFF THIS BAND",48,TXT); return; }
  else { e=put_s(t,"CENTRE "); e=put_fix2(e,swr_at(ci)); e=put_s(e,"  Z "); }
  if(zr>2000.f||zx>2000.f||zx<-2000.f) e=put_s(e,"OVER 2K"); else { e=put_u(e,(uint32_t)(zr+0.5f)); e=put_s(e,zx<0?"-J":"+J"); e=put_u(e,(uint32_t)((zx<0?-zx:zx)+0.5f)); } *e=0;
  if(mk_mode){ ro_line(14,446,2,t,48,TXT); return; }
  ro_line(14,446,2,t,28,TXT);
  if(cur<NBANDS){ const char*h=bf<b->f0?"BELOW BAND: SHORTEN":bf>b->f1?"ABOVE BAND: LENGTHEN":"IN BAND"; int n=0; while(h[n])n++; char p[24]; int k=0; while(k<20-n) p[k++]=' '; for(int j=0;j<n;j++) p[k++]=h[j]; p[k]=0;
    gfx_text(350,446,p,2,(bf<b->f0||bf>b->f1)?WARN:ACC,BG); }
  else ro_line(350,446,2,"",20,TXT); }
static void chart(void){ gfx_fill(10,CY,590,CH+2,BG); tr_on=0; tkx=-1; if(ui_rx_mode) return;
  if(ui_meas_hook&&!rf_on){ gfx_text(40,200,"THIS BAND IS BELOW 23.5 MHZ",3,WARN,BG); gfx_text(40,240,"LOW-BAND SIGNAL SOURCE NOT BUILT YET",2,TXT,BG); return; }
  if(ui_meas_hook&&!have_data){ gfx_text(40,200,"MEASURING...",3,TXT,BG); return; } if(bst[cur].view) chart_smith(0); else chart_swr(0); }
static void chart_refresh(void){             /* new sweep, same view: replace only the trace, so nothing blinks */
  if(tr_on==(bst[cur].view?2:1)){ if(bst[cur].view) chart_smith(1); else chart_swr(1); } else chart(); }
static void band_header(void){ const band_t*b=B(cur); char t[40]; bstate_t*s=&bst[cur];
  gfx_fill(0,0,LCD_W,46,BG); gfx_text(10,8,b->name,4,ACC,BG);
  char*e=put_mhz(t,b->f0); e=put_s(e," - "); e=put_mhz(e,b->f1); e=put_s(e," MHZ"); *e=0; gfx_text(250,6,t,2,TXT,BG);
  if(!ui_meas_hook) gfx_text(250,26,"DEMO DATA - RF ENGINE NOT INSTALLED",2,WARN,BG);
  else if(!rf_on) gfx_text(250,26,"NOT AVAILABLE YET                 ",2,WARN,BG);
  else if(meas_err) gfx_text(250,26,"RECEIVER ERROR                    ",2,WARN,BG);
  else gfx_text(250,26,s->cal_done?"LIVE - CALIBRATED                 ":"LIVE - NOT CALIBRATED (RAW)       ",2,s->cal_done?ACC:WARN,BG);
  const char*c=s->saved?"CAL: SAVED":s->cal_done?"CAL: NOT SAVED":"CAL: NONE"; gfx_text(LCD_W-10-gfx_textw(c,2),6,c,2,s->saved?ACC:DIM,BG); }
static void band_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); band_header(); sweep_range(cur); ro_dirty=1; if(!ui_meas_hook) demo_sweep(B(cur)); else { sw_i=0; have_data=0; } chart(); readout(); for(int i=0;i<6;i++) side_item(i); }
static const char*cal_msg[4]={"","1/3 CONNECT OPEN - PRESS OK","2/3 CONNECT SHORT - PRESS OK","3/3 CONNECT 50 OHM LOAD - OK"};
/* ---------- storage: slot per band (0..NBANDS), slot 30 = settings ---------- */
int (*ui_store_write)(int slot,const void*buf,unsigned len);
const void*(*ui_store_ptr)(int slot);
#define REC_MAGIC 0x4A43414Cu      /* "JCAL" */
#define SET_MAGIC 0x4A534554u      /* "JSET" */
typedef struct { uint32_t magic, sw0, sw1; uint8_t npt, view, swr_i, smith_i, cal, pad[3]; float c[3][NPT][2]; uint32_t sum; } rec_t;
typedef struct { uint32_t magic; uint8_t region, wide, pad[2]; uint32_t sum; } set_t;
static uint32_t csum(const void*p,unsigned n){ const uint8_t*b=p; uint32_t s=0x1234u; while(n--) s=s*31u+*b++; return s; }
static rec_t rec;
static int bslot(int i){ return i<28?i:i==NBANDS?28:32+(i-28); }   /* storage slot: old bands keep theirs, custom stays 28, VHF/UHF get 32/33 */
static const rec_t* rec_ok(int slot){ const rec_t*r=ui_store_ptr(slot); return (r&&r->magic==REC_MAGIC&&r->npt==NPT&&r->sum==csum(r,sizeof(rec_t)-4))?r:0; }
static void band_load(int i){               /* take the stored record if it was made for exactly this sweep range */
  if(!ui_store_ptr) return; const rec_t*r=rec_ok(bslot(i));
  sweep_range(i);
  if((!r||r->sw0!=sw0||r->sw1!=sw1)&&grp_of(i)==1) r=rec_ok(19);     /* MESH US / EU: take over a cal saved on the old Meshtastic pad */
  if(!r||r->sw0!=sw0||r->sw1!=sw1) return;
  bst[i].view=r->view&1; bst[i].swr_i=r->swr_i&3; bst[i].smith_i=r->smith_i<3?r->smith_i:0; bst[i].cal_done=r->cal?1:0; bst[i].saved=1;
  if(r->cal) for(int k=0;k<3;k++) for(int p=0;p<NPT;p++){ calv[i][k][p][0]=r->c[k][p][0]; calv[i][k][p][1]=r->c[k][p][1]; } }
static void bands_load(void){ for(int i=0;i<NBANDS;i++) band_load(i); }
static int band_save(int i){                /* 0 = written and verified */
  if(!ui_store_write) return -1; sweep_range(i);
  for(unsigned k=0;k<sizeof rec;k++) ((uint8_t*)&rec)[k]=0;
  rec.magic=REC_MAGIC; rec.sw0=sw0; rec.sw1=sw1; rec.npt=NPT; rec.view=bst[i].view; rec.swr_i=bst[i].swr_i; rec.smith_i=bst[i].smith_i; rec.cal=bst[i].cal_done;
  if(rec.cal) for(int k=0;k<3;k++) for(int p=0;p<NPT;p++){ rec.c[k][p][0]=calv[i][k][p][0]; rec.c[k][p][1]=calv[i][k][p][1]; }
  rec.sum=csum(&rec,sizeof rec-4); return ui_store_write(bslot(i),&rec,sizeof rec); }
static void set_save(void){ if(!ui_store_write) return; set_t s={SET_MAGIC,(uint8_t)region,(uint8_t)wide,{(uint8_t)avg_i,(uint8_t)bright},0}; s.sum=csum(&s,sizeof s-4); ui_store_write(30,&s,sizeof s); }
static void set_load(void){ if(!ui_store_ptr) return; const set_t*s=ui_store_ptr(30); if(!s||s->magic!=SET_MAGIC||s->sum!=csum(s,sizeof(set_t)-4)) return;
  region=s->region<NREGION?s->region:0; wide=s->wide?1:0; avg_i=s->pad[0]<3?s->pad[0]:0; bright=(s->pad[1]>=1&&s->pad[1]<=5)?s->pad[1]:5; }
/* ---------- menu ---------- */
#define NMENU 9
static const char*menu_lbl[NMENU]={"","CLEAR SAVED CALS","TOUCH CALIBRATION","BRIGHTNESS","","","BATTERY","ABOUT","BACK"};
static rect_t menu_rect(int i){ if(i==NMENU-1){ rect_t r={10,336,780,62}; return r; } rect_t r={(int16_t)(10+(i%2)*395),(int16_t)(56+(i/2)*70),385,62}; return r; }
static void menu_item(int i){ char t[16]; const char*l=menu_lbl[i]; if(i==3){ char*e=put_s(t,"BRIGHTNESS: "); e=put_u(e,(uint32_t)bright); *e=0; l=t; }
  if(i==6){ unsigned mv=ui_batt_hook?ui_batt_hook():0; if(mv<2000u) l="BATTERY: NO READING"; else { char*e=put_s(t,"BATTERY: "); e=put_u(e,mv/1000u); *e++='.'; e=put_u(e,(mv%1000u)/100u); e=put_u(e,(mv%100u)/10u); e=put_s(e," V  "); e=put_u(e,(uint32_t)batt_pct(mv)); *e++='%'; *e=0; l=t; } }
  if(i==5) l=avg_i==0?"AVERAGE: OFF":avg_i==1?"AVERAGE: 2X":"AVERAGE: 4X"; if(i==7&&ui_diag_hook) l="ABOUT / DIAGNOSTICS"; if(i==0){ char*e=put_s(t,"REGION: "); e=put_s(e,region_name[region]); *e=0; l=t; } if(i==4) l=wide?"MARGIN: WIDE":"MARGIN: NORMAL"; button(menu_rect(i),l,0,2,i==focus,0); }
static void menu_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"MENU",4,ACC,BG); for(int i=0;i<NMENU;i++) menu_item(i); }
/* ---------- custom frequency ---------- */
static char fld[2][10]; static int fsel;
static const char*key_lbl[16]={"1","2","3","DEL","4","5","6","CLR","7","8","9","NEXT",".","0","GO","BACK"};
static rect_t key_rect(int i){ rect_t r={(int16_t)(330+(i%4)*116),(int16_t)(60+(i/4)*102),108,94}; return r; }
static void fld_draw(void){ for(int f=0;f<2;f++){ int y=90+f*150; gfx_text(14,y-30,f?"STOP MHZ":"START MHZ",3,DIM,BG);
    gfx_fill(10,y,300,64,PANEL); gfx_frame(10,y,300,64,f==fsel?4:2,f==fsel?ACC:EDGE); gfx_text(22,y+16,fld[f],4,TXT,PANEL); } }
static void custom_draw(void){ gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"CUSTOM FREQUENCY",3,ACC,BG); gfx_text(14,400,"RANGE 1 - 6300 MHZ",2,DIM,BG); fld_draw();
  for(int i=0;i<16;i++) button(key_rect(i),key_lbl[i],0,3,i==focus,0); }
static int parse_khz(const char*s,uint32_t*out){ uint32_t ip=0,fp=0,fd=0; int dot=0,n=0;
  for(;*s;s++,n++){ if(*s=='.'){ if(dot)return 0; dot=1; } else if(dot){ if(fd<3){fp=fp*10+(*s-'0');fd++;} } else { ip=ip*10+(*s-'0'); if(ip>7000)return 0; } }
  if(!n) return 0; while(fd<3){fp*=10;fd++;} *out=ip*1000+fp; return 1; }
/* ---------- navigation ---------- */
static int nitems(void){ return screen==S_GRID?NPG+4:screen==S_BAND?6:screen==S_MENU?NMENU:screen==S_RFID?grp_n[grp]+1:16; }
static rect_t item_rect(int i){ return screen==S_GRID?grid_rect(i):screen==S_BAND?side_rect(i):screen==S_MENU?menu_rect(i):screen==S_RFID?grp_rect(i):key_rect(i); }
static void item_draw(int i){ if(screen==S_GRID)grid_item(i); else if(screen==S_BAND)side_item(i); else if(screen==S_MENU)menu_item(i); else if(screen==S_RFID)grp_item(i); else button(key_rect(i),key_lbl[i],0,3,i==focus,0); }
static void go(int s,int f){ screen=s; focus=f; cal_step=0; mk_mode=0;
  if(s==S_BAND) sweep_range(cur);
  rf_on=ui_meas_hook&&s==S_BAND&&sw0>=50u; meas_err=0;
  if(ui_rf_hook&&!rf_on) ui_rf_hook(0); if(s==S_GRID)grid_draw(); else if(s==S_BAND)band_draw(); else if(s==S_MENU)menu_draw(); else if(s==S_RFID)grp_draw(); else custom_draw(); }
static void activate(int i){ bstate_t*s=&bst[cur];
  if(screen==S_GRID){
    if(i<NPG){ int k=page_list[pg][i]; if(k==P_RFID||k==P_MESH){ grp=k==P_RFID?0:1; go(S_RFID,0); } else { cur=k; go(S_BAND,0); } return; }
    int j=i-NPG;
    if(j==0||j==3){ pg^=1; go(S_GRID,NPG+j); }                        /* < and > flip the page; focus stays on the arrow */
    else if(j==1){ fld[0][0]=fld[1][0]=0; fsel=0; go(S_CUSTOM,0); }
    else go(S_MENU,0);
    return; }
  if(screen==S_RFID){ if(i<grp_n[grp]){ cur=grp_first[grp]+i; go(S_BAND,0); } else { int p=grid_pos(grp_pad[grp]); go(S_GRID,p); } return; }
  if(screen==S_BAND){
    if(i==0){ s->view^=1; chart(); side_item(0); side_item(1); }
    else if(i==1){ if(s->view&&!ui_rx_mode) s->smith_i=(s->smith_i+1)%3; else s->swr_i=(s->swr_i+1)%4; chart(); side_item(1); }
    else if(i==2){
      if(ui_meas_hook&&(!s->cal_done||!have_data)){ toast("CALIBRATE FIRST, THEN USE THE MARKER",WARN); return; }
      mk_mode=(mk_mode+1)%3;
      if(mk_mode==1){ float mv=1e9f; for(int k=0;k<NPT;k++){ float v=swr_at(k); if(v<mv){mv=v;mk_i=k;} } }       /* starts on the best point */
      side_item(2); chart(); readout(); }
    else if(i==3){ if(ui_meas_hook&&!rf_on){ toast("NOT AVAILABLE ON THIS BAND YET",WARN); return; } mk_mode=0; side_item(2); cal_step=1; toast(cal_msg[1],FOCUS); }
    else if(i==4){
      static int armed, armed_band;
      if(ui_store_write&&s->saved&&!(armed&&armed_band==cur)){ armed=1; armed_band=cur; toast("SAVED. PRESS AGAIN TO CLEAR IT",WARN); return; }
      if(ui_store_write&&s->saved){ static const uint32_t zero=0; armed=0; int e=ui_store_write(bslot(cur),&zero,4);
        if(!e){ s->saved=0; s->cal_done=0; mk_mode=0; side_item(2); sw_i=0; band_header(); } toast(e?"CLEAR FAILED":"CAL FOR THIS BAND CLEARED",e?WARN:ACC); return; }
      armed=0;
      if(!ui_store_write){ s->saved=s->cal_done; band_header(); toast(s->cal_done?"SAVED: CAL + VIEW SETTINGS":"SAVED VIEW - NO CAL YET",ACC); }
      else { int e=band_save(cur); sweep_range(cur); sw_i=0; s->saved=!e; band_header();
        if(e){ char t[32]; char*q=put_s(t,"SAVE FAILED - CODE "); q=put_u(q,(uint32_t)e); *q=0; toast(t,WARN); }
        else toast(s->cal_done?"SAVED - KEPT AFTER POWER OFF":"SAVED VIEW - NO CAL YET",ACC); } }
    else if(grp_of(cur)>=0){ grp=grp_of(cur); go(S_RFID,cur-grp_first[grp]); }
    else { int p=cur<NBANDS?grid_pos(cur):-1; go(S_GRID,p>=0?p:NPG+1); }
    return; }
  if(screen==S_MENU){ if(i==NMENU-1){ go(S_GRID,NPG+2); return; }
    gfx_fill(10,408,780,62,BG);
    if(i==0){ int old=region; region=(region+1)%NREGION;
      for(int k=0;k<NBANDS;k++) if(bands_r[old][k].f0!=bands[k].f0||bands_r[old][k].f1!=bands[k].f1){ bst[k].cal_done=0; bst[k].saved=0; }   /* a cal only fits the range it was made for */
      bands_load(); set_save();                                 /* saved cals made for the new edges come back */
      menu_item(0); gfx_text(14,426,region?"EU BAND EDGES IN USE":"US BAND EDGES IN USE",3,ACC,BG); }
    else if(i==4){ wide=!wide; for(int k=0;k<NBANDS;k++){ bst[k].cal_done=0; bst[k].saved=0; } bands_load(); set_save(); menu_item(4);
      gfx_text(14,412,wide?"WIDE MARGIN: SEES FURTHER OFF-BAND":"NORMAL MARGIN",3,ACC,BG); gfx_text(14,446,"SWEEP RANGES CHANGED - CALS SAVED FOR THIS MARGIN ARE KEPT",2,TXT,BG); }
    else if(i==2&&ui_touch_cal_hook){ ui_touch_cal_hook(); menu_draw(); }
    else if(i==3){ bright=bright%5+1; if(ui_bl_hook) ui_bl_hook(bright); set_save(); menu_item(3); }
    else if(i==6){ menu_item(6); }                               /* press to re-read */
    else if(i==5){ avg_i=(avg_i+1)%3; set_save(); menu_item(5); gfx_text(14,426,avg_i?"STEADIER TRACE, SLOWER SWEEP":"FASTEST SWEEP",3,ACC,BG); }
    else if(i==1){ static int armed; int n=0; for(int k=0;k<=NBANDS;k++) n+=bst[k].saved;
      if(!armed){ armed=1; char t[40]; char*q=put_u(t,(uint32_t)n); q=put_s(q," SAVED - PRESS AGAIN TO CLEAR ALL"); *q=0; gfx_text(14,426,t,3,WARN,BG); return; }
      armed=0; static const uint32_t zero=0; int e=0;
      for(int k=0;k<=NBANDS;k++){ if(bst[k].saved&&ui_store_write) e|=ui_store_write(bslot(k),&zero,4); bst[k].cal_done=0; bst[k].saved=0; }
      gfx_text(14,426,e?"CLEAR FAILED":"ALL CALIBRATIONS CLEARED",3,e?WARN:ACC,BG); }
    else if(i==7&&ui_diag_hook){ ui_diag_hook(); menu_draw(); }
    else gfx_text(14,426,i==7?(ui_about_text?ui_about_text:"JOAT SDR V1.2 - J0AT.COM"):"COMING IN THE NEXT BUILD",3,i==7?ACC:WARN,BG);
    return; }
  /* custom keypad */
  char*f=fld[fsel]; int n=0; while(f[n])n++; const char*k=key_lbl[i];
  if(i==3){ if(n)f[n-1]=0; } else if(i==7){ f[0]=0; } else if(i==11){ fsel^=1; }
  else if(i==15){ go(S_GRID,NPG+1); return; }
  else if(i==14){ uint32_t a,b; if(parse_khz(fld[0],&a)&&parse_khz(fld[1],&b)&&a>=100&&b<=6300000&&a<b){ custom.f0=a; custom.f1=b; cur=NBANDS; bst[NBANDS]=(bstate_t){0}; bst[NBANDS].swr_i=ui_rx_mode?0:SWR_DEFAULT; band_load(NBANDS); go(S_BAND,0); return; }
    gfx_fill(10,420,310,50,BG); gfx_text(14,430,"CHECK START/STOP",2,WARN,BG); return; }
  else if(n<8){ f[n]=k[0]; f[n+1]=0; }
  fld_draw(); }
void ui_event(int ev,int x,int y){
  if(screen==S_BAND&&cal_step){            /* calibration wizard owns input */
    if(ev==EV_LEFT){ cal_step=0; sw_i=0; readout(); return; }
    if(ev==EV_OK||ev==EV_TOUCH){
      if(ui_meas_hook){                    /* measure the standard that is fitted now: two sweeps, averaged */
        toast(cal_step==1?"MEASURING OPEN...":cal_step==2?"MEASURING SHORT...":"MEASURING LOAD...",TXT);
        float(*c)[2]=calv[cur][cal_step-1];
        for(int i=0;i<NPT;i++){ float a,b,c2,d; if(ui_meas_hook(pt_khz(i),&a,&b)||ui_meas_hook(pt_khz(i),&c2,&d)){ cal_step=0; meas_err=1; band_header(); toast("RECEIVER ERROR - CAL STOPPED",WARN); return; }
          c[i][0]=0.5f*(a+c2); c[i][1]=0.5f*(b+d); } }
      if(++cal_step>3){ cal_step=0; bst[cur].cal_done=1; bst[cur].saved=0; sw_i=0; band_header(); toast("CAL DONE - PRESS SAVE TO KEEP",ACC); } else toast(cal_msg[cal_step],FOCUS); }
    return; }
  if(screen==S_BAND&&(have_data||!ui_meas_hook)&&(bst[cur].cal_done||!ui_meas_hook)){
    if(ev==EV_TOUCH&&x>=CX&&x<600&&y>=CY&&y<CY+CH){            /* touch on the chart puts the marker there */
      int best=-1;
      if(!bst[cur].view){ int px=CX+52, pw=CW-70; best=((x-px)*(NPT-1)+(pw-2)/2)/(pw-2); if(best<0)best=0; if(best>NPT-1)best=NPT-1; }
      else if(tr_on==2){ int32_t bd=0x7FFFFFFF; for(int k=0;k<NPT;k++){ int32_t dx=tx[k]-x, dy=ty[k]-y, d=dx*dx+dy*dy; if(d<bd){bd=d;best=k;} } }
      if(best>=0){ int was=mk_mode, of=focus; mk_i=best; mk_mode=1; focus=2; if(of!=2) side_item(of); side_item(2);      /* a tap also selects MARKER: < > so the buttons fine-step from there */
        if(was) chart_refresh(); else chart(); readout(); }
      return; }
    if(mk_mode==1&&focus==2&&(ev==EV_LEFT||ev==EV_RIGHT)){     /* buttons step the marker while MARKER: < > is selected */
      mk_i+=ev==EV_LEFT?-1:1; if(mk_i<0)mk_i=0; if(mk_i>NPT-1)mk_i=NPT-1; chart_refresh(); readout(); return; } }
  int n=nitems(), old=focus;
  if(ev==EV_LEFT) focus=(focus+n-1)%n; else if(ev==EV_RIGHT) focus=(focus+1)%n;
  else if(ev==EV_OK){ activate(focus); return; }
  else if(ev==EV_TOUCH){ for(int i=0;i<n;i++) if(hit(item_rect(i),x,y)){ focus=i; if(old!=i){ item_draw(old); item_draw(i);} activate(i); return; } return; }
  if(old!=focus){ item_draw(old); item_draw(focus); } }
void (*ui_touch_cal_hook)(void);
int ui_band_active(void){ return screen==S_BAND&&!cal_step&&rf_on; }
int ui_sweep_step(void){                    /* one sweep point per call; redraws when a sweep completes. Returns 1 while sweeping. */
  if(!ui_band_active()) return 0;
  float re=0.f,im=0.f; int n=1<<avg_i;
  for(int k=0;k<n;k++){ float a,b; if(ui_meas_hook(pt_khz(sw_i),&a,&b)){ if(!meas_err){ meas_err=1; band_header(); } return 1; } re+=a; im+=b; }
  re/=(float)n; im/=(float)n;
  if(meas_err){ meas_err=0; band_header(); }
  r_re[sw_i]=re; r_im[sw_i]=im; apply_cal(sw_i);
  if(++sw_i>=NPT){ sw_i=0; have_data=1; chart_refresh(); readout(); }
  return 1; }
#ifdef HOST
void ui_dbg(int i,float*re,float*im,unsigned*khz){ *re=g_re[i]; *im=g_im[i]; *khz=pt_khz(i); }
#endif
int ui_gain(void){ return bst[cur].swr_i; }
void ui_splash(void){ for(int i=0;i<=NBANDS;i++) bst[i].swr_i=ui_rx_mode?0:SWR_DEFAULT; set_load(); if(ui_bl_hook) ui_bl_hook(bright); bands_load(); splash(); delay_ms(3000); }
void ui_home(void){ go(S_GRID,0); }
void ui_start(void){ ui_splash(); ui_home(); }
