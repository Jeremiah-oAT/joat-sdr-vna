/*
 * JoAT SDR Antenna Analyzer - user interface for the NanoVNA-H (320x240).
 * Copyright (c) 2026 JoAT. GPL-3 or later (see joat_h.h).
 *
 * Screens: splash, home (3 pages of band pads), band groups (Meshtastic, RFID / NFC), band (SWR or Smith
 * chart, scale, marker, open/short/load calibration, save), custom range keypad, menu, about.
 * Kept to small stack use: the firmware runs this in a thread with a 1 KB stack.
 */
#include "joat_h.h"

#define JOAT_VERSION "V1.0"

/* ---------- colours (same scheme as the NanoVNA-F V3 version) ---------- */
#define BG     JRGB(14,18,24)
#define PANEL  JRGB(30,40,52)
#define EDGE   JRGB(70,90,110)
#define FOCUS  JRGB(255,190,0)
#define TXT    JRGB(235,240,245)
#define DIM    JRGB(140,155,170)
#define ACC    JRGB(0,230,120)
#define TRACE  JRGB(255,220,0)
#define TRACEO JRGB(150,120,40)
#define WARN   JRGB(255,120,40)
#define BANDC  JRGB(0,160,220)
#define GRID   JRGB(40,52,66)
#define WHITE  JRGB(255,255,255)
#define SHADOW JRGB(58,58,58)
#define OUTBG  JRGB(22,14,16)
#define INBG   JRGB(8,10,14)

/* ---------- small text helpers (no printf: keeps flash and stack small) ---------- */
static char *put_s(char *p, const char *s){ while(*s) *p++=*s++; *p=0; return p; }
static char *put_u(char *p, uint32_t v){ char t[11]; int n=0; do{ t[n++]=(char)('0'+v%10); v/=10; }while(v); while(n) *p++=t[--n]; *p=0; return p; }
static char *put_fix2(char *p, float v){ if(v<0){ *p++='-'; v=-v; } if(v>99.99f) v=99.99f; uint32_t c=(uint32_t)(v*100.f+0.5f); p=put_u(p,c/100); *p++='.'; *p++=(char)('0'+c/10%10); *p++=(char)('0'+c%10); *p=0; return p; }
static char *put_mhz(char *p, uint32_t khz){              /* MHz with as many decimals as needed (max 3) */
  p=put_u(p,khz/1000); uint32_t r=khz%1000; if(!r) return p;
  *p++='.'; *p++=(char)('0'+r/100); r%=100; if(r){ *p++=(char)('0'+r/10); r%=10; if(r) *p++=(char)('0'+r); } *p=0; return p; }

/* ---------- bands (kHz) ---------- */
typedef struct { const char *name, *sub; uint32_t f0, f1; } band_t;
#define NB 28                         /* band index NB = custom range */
static const band_t bands_r[2][NB] = {
 { {"160M","1.8-2.0",1800,2000},{"80M","3.5-4.0",3500,4000},{"60M","5.3-5.4",5330,5410},{"40M","7.0-7.3",7000,7300},
   {"30M","10.1-10.15",10100,10150},{"20M","14.0-14.35",14000,14350},{"17M","18.07-18.17",18068,18168},{"15M","21.0-21.45",21000,21450},
   {"12M","24.89-24.99",24890,24990},{"CB 11M","26.97-27.41",26965,27405},{"10M","28.0-29.7",28000,29700},{"6M","50-54",50000,54000},
   {"AIRBAND","118-137",118000,137000},{"2M","144-148",144000,148000},{"MARINE","156-162",156000,162025},{"315 MHZ","314-316",314000,316000},
   {"70CM","420-450",420000,450000},{"ISM 433","433-435",433050,434790},{"GMRS/FRS","462-468",462500,467750},{"VHF","136-174",136000,174000},
   {"UHF","400-480",400000,480000},{"MESH US","902-928",902000,928000},{"MESH EU","863-870",863000,870000},{"LF RFID","125/134 KHZ",100,150},
   {"NFC / HF","13.56",13553,13567},{"UHF RFID","902-928",902000,928000},{"ADS-B","1090",1088000,1092000},{"23CM","1240-1300",1240000,1300000} },
 { {"160M","1.81-2.0",1810,2000},{"80M","3.5-3.8",3500,3800},{"60M","5.35-5.37",5351,5367},{"40M","7.0-7.2",7000,7200},
   {"30M","10.1-10.15",10100,10150},{"20M","14.0-14.35",14000,14350},{"17M","18.07-18.17",18068,18168},{"15M","21.0-21.45",21000,21450},
   {"12M","24.89-24.99",24890,24990},{"CB 11M","26.97-27.41",26965,27405},{"10M","28.0-29.7",28000,29700},{"6M","50-52",50000,52000},
   {"AIRBAND","118-137",118000,137000},{"2M","144-146",144000,146000},{"MARINE","156-162",156000,162025},{"315 MHZ","314-316",314000,316000},
   {"70CM","430-440",430000,440000},{"ISM 433","433-435",433050,434790},{"PMR446","446.0-446.2",446000,446200},{"VHF","136-174",136000,174000},
   {"UHF","400-480",400000,480000},{"MESH US","902-928",902000,928000},{"MESH EU","863-870",863000,870000},{"LF RFID","125/134 KHZ",100,150},
   {"NFC / HF","13.56",13553,13567},{"UHF RFID","865-868",865000,868000},{"ADS-B","1090",1088000,1092000},{"23CM","1240-1300",1240000,1300000} } };
static band_t custom = {"CUSTOM","",144000,148000};

#define G_MESH (-1)
#define G_RFID (-2)
static const int8_t page_list[3][9] = {
  { 13,16,19, 20,G_MESH,18, 15,17,5 },          /* 2M 70CM VHF / UHF MESH GMRS / 315 433 20M */
  { G_RFID,12,14, 9,10,11, 26,27,3 },           /* RFID AIRBAND MARINE / CB 10M 6M / ADS-B 23CM 40M */
  { 0,1,2, 4,6,7, 8,-9,-9 } };                  /* 160 80 60 / 30 17 15 / 12 */
static const uint8_t page_n[3] = {9,9,7};
static const int8_t grp_first[2] = {21,23}, grp_n[2] = {2,3};

/* ---------- state ---------- */
enum { S_HOME, S_GROUP, S_BAND, S_MENU, S_CUSTOM, S_ABOUT };
static int screen, focus, pg, grp, cur, region, wide;
static int view, scale_i, smith_i, mk_mode, mk_i, cal_step, have_data, cal_on, saved_cur, toast_on;
static uint32_t sw0, sw1;                       /* sweep range, kHz */
static int16_t tx[JNPT], ty[JNPT]; static uint8_t tl[JNPT]; static int tr_on, tmx=-1, tmy;
static uint32_t saved_mask;                     /* bit per band (NB+1 bits): a calibration is stored */

static const band_t *B(int i){ return i>=NB ? &custom : &bands_r[region][i]; }

/* ---------- drawing helpers ---------- */
typedef struct { int16_t x, y, w, h; } rect_t;
static int hit(rect_t r, int x, int y){ return x>=r.x && x<r.x+r.w && y>=r.y && y<r.y+r.h; }
static void frame(int x, int y, int w, int h, int t, uint16_t c){ jh_fill(x,y,w,t,c); jh_fill(x,y+h-t,w,t,c); jh_fill(x,y,t,h,c); jh_fill(x+w-t,y,t,h,c); }
static void ctext(int cx, int y, const char *s, int sz, uint16_t fg, uint16_t bg){ jh_text(cx-jh_textw(s,sz)/2,y,s,sz,fg,bg); }
static void button(rect_t r, const char *l1, const char *l2, int foc, int dot){
  jh_fill(r.x,r.y,r.w,r.h,PANEL); frame(r.x,r.y,r.w,r.h,foc?3:1,foc?FOCUS:EDGE);
  int s1 = jh_textw(l1,2) <= r.w-8 && r.h >= 36 ? 2 : 1;
  int h = 10*s1 + (l2 ? 12 : 0), y = r.y + (r.h-h)/2;
  ctext(r.x+r.w/2, y, l1, s1, TXT, PANEL);
  if(l2) ctext(r.x+r.w/2, y+10*s1+2, l2, 1, DIM, PANEL);
  if(dot) jh_fill(r.x+r.w-9, r.y+5, 5, 5, ACC); }
static void line_at(int x, int y, int w, const char *s, uint16_t fg){ jh_fill(x,y,w,11,BG); jh_text(x,y,s,1,fg,BG); }

/* ---------- storage: 3 band records per 2 KB page ---------- */
#define REC_MAGIC 0x4A48434Cu                   /* "JHCL" */
typedef struct { uint32_t magic; uint8_t band, npt, region, wide; uint32_t f0, f1; float scale[3]; int16_t q[3][JNPT][2]; uint32_t sum; } rec_t;
#define REC_STRIDE 648
static uint32_t rsum(const rec_t *r){ const uint8_t *b=(const uint8_t*)r; uint32_t s=0x5A17u; for(unsigned i=0;i<sizeof(rec_t)-4;i++) s=s*31u+b[i]; return s; }
static int slot_of(int band){ return band; }    /* 0..NB, NB = custom */
static const rec_t *rec_get(int slot){
  int pgi=slot/3; if(pgi>=jh_pages()) return 0;
  const rec_t *r=(const rec_t*)(jh_page(pgi)+(slot%3)*REC_STRIDE);
  return (r->magic==REC_MAGIC && r->npt==JNPT && r->sum==rsum(r)) ? r : 0; }

static void sweep_range(int i){                 /* band plus margin either side, so an off-tune antenna still shows */
  const band_t *b=B(i); sw0=b->f0; sw1=b->f1; if(i>=NB) return;
  uint32_t m=(b->f1-b->f0)/(wide?1:4), c=(b->f0/2+b->f1/2)/(wide?12:50); if(c>m) m=c;
  sw0 = b->f0>m+1 ? b->f0-m : 1; sw1 = b->f1+m; if(sw1>2700000) sw1=2700000; }
static uint32_t pt_khz(int i){ return sw0 + (uint32_t)(((uint64_t)(sw1-sw0)*(uint32_t)i)/(JNPT-1)); }

static int rec_valid_for(const rec_t *r){ return r && r->f0==sw0 && r->f1==sw1; }
static void refresh_saved_mask(void){
  int keep=cur; saved_mask=0;
  for(int i=0;i<=NB;i++){ cur=i; sweep_range(i); if(rec_valid_for(rec_get(slot_of(i)))) saved_mask|=1u<<i; }
  cur=keep; }
static int band_save(int i){                    /* quantise the current error terms into the band's slot */
  int slot=slot_of(i), pgi=slot/3; if(pgi>=jh_pages()) return 1;
  uint8_t *buf=jh_scratch(); const uint8_t *src=jh_page(pgi);
  for(int k=0;k<2048;k++) buf[k]=src[k];
  rec_t *r=(rec_t*)(buf+(slot%3)*REC_STRIDE);
  r->magic=REC_MAGIC; r->band=(uint8_t)i; r->npt=JNPT; r->region=(uint8_t)region; r->wide=(uint8_t)wide; r->f0=sw0; r->f1=sw1;
  for(int t=0;t<3;t++){ float mx=1e-6f, re, im;
    for(int p=0;p<JNPT;p++){ jh_cal_term_get(t,p,&re,&im); if(re<0) re=-re; if(im<0) im=-im; if(re>mx) mx=re; if(im>mx) mx=im; }
    r->scale[t]=mx/32000.f;
    for(int p=0;p<JNPT;p++){ jh_cal_term_get(t,p,&re,&im); float k=32000.f/mx; float a=re*k, b=im*k;
      r->q[t][p][0]=(int16_t)(a<0?a-0.5f:a+0.5f); r->q[t][p][1]=(int16_t)(b<0?b-0.5f:b+0.5f); } }
  r->sum=rsum(r);
  return jh_page_write(pgi,buf); }
static int band_clear(int i){
  int slot=slot_of(i), pgi=slot/3; if(pgi>=jh_pages()) return 1;
  uint8_t *buf=jh_scratch(); const uint8_t *src=jh_page(pgi);
  for(int k=0;k<2048;k++) buf[k]=src[k];
  ((rec_t*)(buf+(slot%3)*REC_STRIDE))->magic=0;
  return jh_page_write(pgi,buf); }
static int band_load(int i){                    /* 1 if a calibration for this exact range was loaded */
  const rec_t *r=rec_get(slot_of(i));
  if(!rec_valid_for(r)) return 0;
  for(int t=0;t<3;t++) for(int p=0;p<JNPT;p++) jh_cal_term_set(t,p,r->q[t][p][0]*r->scale[t],r->q[t][p][1]*r->scale[t]);
  jh_cal_apply(sw0*1000u,sw1*1000u); return 1; }

/* ---------- home screen ---------- */
#define NPG (page_n[pg])
static rect_t home_rect(int i){
  if(i<NPG){ rect_t r={(int16_t)(4+(i%3)*105),(int16_t)(20+(i/3)*58),101,54}; return r; }
  i-=NPG;
  if(i==0){ rect_t r={4,198,48,38}; return r; }
  if(i==1){ rect_t r={56,198,124,38}; return r; }
  if(i==2){ rect_t r={184,198,80,38}; return r; }
  rect_t r={268,198,48,38}; return r; }
static int grp_saved(int g){ int s=0; for(int k=0;k<grp_n[g];k++) s|= (saved_mask>>(grp_first[g]+k))&1; return s; }
static void home_item(int i){
  if(i<NPG){ int k=page_list[pg][i];
    if(k==G_MESH) button(home_rect(i),"MESHTASTIC","US / EU",i==focus,grp_saved(0));
    else if(k==G_RFID) button(home_rect(i),"RFID / NFC","LF HF UHF",i==focus,grp_saved(1));
    else button(home_rect(i),B(k)->name,B(k)->sub,i==focus,(saved_mask>>k)&1);
    return; }
  int j=i-NPG; button(home_rect(i), j==0?"<":j==1?"CUSTOM":j==2?"MENU":">", 0, i==focus, 0); }
static void batt_draw(void){
  unsigned mv=jh_batt_mv(); jh_fill(250,2,68,14,BG); if(mv<2000) return;
  static const uint16_t th[19]={4044,3984,3935,3893,3836,3796,3731,3707,3689,3670,3648,3621,3582,3552,3515,3468,3440,3398,3335};
  int p=5; for(int i=0;i<19;i++) if(mv>=th[i]){ p=100-5*i; break; }
  char t[8]; char *e=put_u(t,(uint32_t)p); *e++='%'; *e=0; uint16_t c=p<15?WARN:ACC;
  jh_text(286-jh_textw(t,1),4,t,1,c,BG); frame(290,4,24,11,1,TXT); jh_fill(314,7,2,5,TXT); jh_fill(292,6,20*p/100,7,c); }
static void home_draw(void){
  jh_fill(0,0,JW,JH,BG); jh_text(4,4,"JOAT SDR",1,ACC,BG);
  jh_text(64,4,region?"EU":"US",1,BANDC,BG);
  { char t[12]; char *e=put_s(t,"PAGE "); e=put_u(e,(uint32_t)pg+1); e=put_s(e,"/3"); jh_text(150,4,t,1,DIM,BG); }
  batt_draw();
  for(int i=0;i<NPG+4;i++) home_item(i); }
static int home_band_pos(int band){ for(int p=0;p<3;p++) for(int i=0;i<page_n[p];i++) if(page_list[p][i]==band){ pg=p; return i; } return -1; }

/* ---------- group screen (Meshtastic, RFID / NFC) ---------- */
static rect_t grp_rect(int i){ int n=grp_n[grp]; if(i<n){ int w=(312-(n-1)*6)/n; rect_t r={(int16_t)(4+i*(w+6)),46,(int16_t)w,110}; return r; } rect_t r={4,198,312,38}; return r; }
static void grp_item(int i){ int k=grp_first[grp]+i; if(i<grp_n[grp]) button(grp_rect(i),B(k)->name,B(k)->sub,i==focus,(saved_mask>>k)&1); else button(grp_rect(i),"BACK",0,i==focus,0); }
static void grp_draw(void){
  jh_fill(0,0,JW,JH,BG);
  jh_text(4,4,grp?"RFID / NFC":"MESHTASTIC",2,ACC,BG);
  jh_text(4,28,grp?"PICK THE TAG FAMILY":"PICK YOUR NODE'S FREQUENCY PLAN",1,DIM,BG);
  jh_text(4,166,grp?"LF IS BELOW 1 MHZ: TREAT AS A GUIDE":"EACH HAS ITS OWN CALIBRATION",1,DIM,BG);
  for(int i=0;i<=grp_n[grp];i++) grp_item(i); }
static int grp_of(int band){ for(int g=0;g<2;g++) if(band>=grp_first[g] && band<grp_first[g]+grp_n[g]) return g; return -1; }

/* ---------- band screen ---------- */
#define CX 0
#define CY 22
#define CW 234
#define CH 160
#define PX 30
#define PY (CY+6)
#define PW 198
#define PH 136
static const float swr_max[4]={3.f,2.f,6.f,11.f}; static const char *swr_lbl[4]={"SCALE 1-3","SCALE 1-2","SCALE 1-6","SCALE 1-11"};
static const char *smith_lbl[3]={"FULL CHART","ZOOM SWR 3","ZOOM SWR 1.7"}; static const float smith_zoom[3]={1.f,2.f,4.f};
static rect_t side_rect(int i){ rect_t r={238,(int16_t)(22+i*36),80,34}; return r; }
static void side_item(int i){
  static const char *L[6]={0,0,0,"CALIBRATE","SAVE","BACK"};
  const char *l=L[i];
  if(i==0) l=view?"VIEW SMITH":"VIEW SWR";
  if(i==1) l=view?smith_lbl[smith_i]:swr_lbl[scale_i];
  if(i==2) l=mk_mode==1?"MARKER < >":mk_mode?"MARKER HOLD":"MARKER OFF";
  if(i==3&&cal_step) l=cal_step==1?"OPEN: GO":cal_step==2?"SHORT: GO":"LOAD: GO";
  button(side_rect(i),l,0,i==focus,0); }
static float swr_at(int i){ float re,im; jh_gamma(i,&re,&im); float g=re*re+im*im; if(g>=0.9801f) return 99.f; g=__builtin_sqrtf(g); return (1.f+g)/(1.f-g); }
static int in_band(int i){ if(cur>=NB) return 1; uint32_t f=pt_khz(i); return f>=B(cur)->f0 && f<=B(cur)->f1; }
static int bx(uint32_t khz){ if(khz<sw0) khz=sw0; if(khz>sw1) khz=sw1; return PX+(int)(((uint64_t)(khz-sw0)*(PW-1))/(sw1-sw0)); }
static void header(void){
  const band_t *b=B(cur); char t[40]; char *e;
  jh_fill(0,0,JW,21,BG); jh_text(4,1,b->name,2,ACC,BG);
  e=put_mhz(t,b->f0); e=put_s(e,"-"); e=put_mhz(e,b->f1); e=put_s(e," MHZ"); jh_text(160,0,t,1,TXT,BG);
  const char *s; uint16_t c=WARN;
  if(!have_data) s="MEASURING..."; else if(cal_on){ s=((saved_mask>>cur)&1)?"CALIBRATED - SAVED":"CALIBRATED - NOT SAVED"; c=ACC; } else s="NOT CALIBRATED (RAW)";
  jh_text(160,11,s,1,c,BG); }
static void swr_bg(int x, int y, int w, int h){             /* repaint plot background with the in-band tint */
  int px=PX, py=PY, pw=PW, ph=PH, e0=cur<NB?bx(B(cur)->f0):px, e1=cur<NB?bx(B(cur)->f1):px+pw-1;
  if(x<px){ w-=px-x; x=px; } if(y<py){ h-=py-y; y=py; } if(x+w>px+pw) w=px+pw-x; if(y+h>py+ph) h=py+ph-y; if(w<=0||h<=0) return;
  int a=x, b2=x+w; if(e0>a){ int z=e0<b2?e0:b2; jh_fill(a,y,z-a,h,OUTBG); a=z; } if(a<b2){ int z=e1+1<b2?e1+1:b2; if(z>a){ jh_fill(a,y,z-a,h,INBG); a=z; } } if(a<b2) jh_fill(a,y,b2-a,h,OUTBG); }
static void swr_grid(int full){
  float mx=swr_max[scale_i]; char t[8];
  for(int d=0;d<=4;d++){ int y=PY+PH-1-(PH-1)*d/4; if(d&&d<4) for(int x=PX;x<PX+PW;x+=3) jh_fill(x,y,1,1,GRID);
    if(full){ put_fix2(t,1.f+(mx-1.f)*d/4); t[3]=0; jh_text(2,y-5,t,1,DIM,BG); } }
  if(cur<NB){ int e0=bx(B(cur)->f0), e1=bx(B(cur)->f1); jh_fill(e0,PY,1,PH,BANDC); jh_fill(e1,PY,1,PH,BANDC); }
  frame(PX-1,PY-1,PW+2,PH+2,1,EDGE); }
static void chart_swr(int refresh){
  float mx=swr_max[scale_i];
  if(!refresh){ swr_bg(PX,PY,PW,PH); char t[16]; put_mhz(t,sw0); jh_text(PX,PY+PH+4,t,1,DIM,BG); put_mhz(t,sw1); jh_text(PX+PW-jh_textw(t,1),PY+PH+4,t,1,DIM,BG); }
  else { for(int i=1;i<JNPT;i++){ int y0=ty[i-1], y1=ty[i]; if(y0>y1){ int q=y0; y0=y1; y1=q; } swr_bg(tx[i-1]-1,y0-1,tx[i]-tx[i-1]+3,y1-y0+3); } if(tmx>=0) swr_bg(tmx,PY,2,PH); }
  swr_grid(!refresh);
  int best=0; float bv=1e9f;
  for(int i=0;i<JNPT;i++){ float v=swr_at(i); if(v<bv){ bv=v; best=i; } if(v>mx) v=mx;
    tx[i]=(int16_t)(PX+(PW-1)*i/(JNPT-1)); ty[i]=(int16_t)(PY+PH-1-(int)((PH-1)*(v-1.f)/(mx-1.f))); }
  tmx=-1;
  if(mk_mode){ tmx=tx[mk_i]; jh_fill(tmx,PY,2,PH,WHITE); } else if(cal_on){ tmx=tx[best]; jh_fill(tmx,PY,1,PH,ACC); }
  for(int i=1;i<JNPT;i++) jh_line(tx[i-1],ty[i-1],tx[i],ty[i],in_band(i)?TRACE:TRACEO);
  tr_on=1; }
#define SCX 117
#define SCY (CY+82)
#define SR  76
static void smith_circle(int cx, int cy, int r, uint16_t c){   /* clipped to the chart disc */
  /* simple midpoint circle, clipped */
  int x=r, y=0, err=1-r;
  while(x>=y){ int P[8][2]={{x,y},{y,x},{-y,x},{-x,y},{-x,-y},{-y,-x},{y,-x},{x,-y}};
    for(int k=0;k<8;k++){ int X=cx+P[k][0], Y=cy+P[k][1], dx=X-SCX, dy=Y-SCY; if(dx*dx+dy*dy<=SR*SR) jh_fill(X,Y,1,1,c); }
    y++; if(err<0) err+=2*y+1; else { x--; err+=2*(y-x)+1; } } }
static void chart_smith(int refresh){
  float z=smith_zoom[smith_i], U=SR*z;
  if(refresh){ for(int i=1;i<JNPT;i++) if(tl[i]) jh_line(tx[i-1],ty[i-1],tx[i],ty[i],BG); jh_fill(tmx-3,tmy-3,7,7,BG); }
  smith_circle(SCX,SCY,SR,EDGE);
  static const float rr[]={0.2f,0.5f,1.f,2.f,5.f};
  for(int k=0;k<5;k++){ float c=rr[k]/(1.f+rr[k]), rad=1.f/(1.f+rr[k]); smith_circle(SCX+(int)(c*U),SCY,(int)(rad*U),GRID); }
  for(int k=0;k<5;k++){ float rad=1.f/rr[k]; smith_circle(SCX+(int)U,SCY-(int)(rad*U),(int)(rad*U),GRID); smith_circle(SCX+(int)U,SCY+(int)(rad*U),(int)(rad*U),GRID); }
  jh_fill(SCX-SR,SCY,2*SR,1,GRID); jh_fill(SCX-1,SCY-1,3,3,ACC);
  if(!refresh){ jh_text(2,CY+2,smith_lbl[smith_i],1,DIM,BG); }
  int ci=cur<NB?(int)((float)(JNPT-1)*(float)(B(cur)->f0/2+B(cur)->f1/2-sw0)/(float)(sw1-sw0)+0.5f):JNPT/2, lx=0, ly=0, lin=0, mx=SCX, my=SCY;
  for(int i=0;i<JNPT;i++){ float re,im; jh_gamma(i,&re,&im); float px=re*U, py=im*U, d2=px*px+py*py, lim=(float)(SR-2); int in=1;
    if(d2>lim*lim){ float k=lim/__builtin_sqrtf(d2); in= z<1.5f || d2<=(lim*1.15f)*(lim*1.15f); px*=k; py*=k; }
    int x=SCX+(int)px, y=SCY-(int)py;
    tl[i]=(uint8_t)(i&&in&&lin); tx[i]=(int16_t)x; ty[i]=(int16_t)y;
    if(tl[i]) jh_line(lx,ly,x,y,in_band(i)?TRACE:TRACEO);
    lx=x; ly=y; lin=in; if(i==(mk_mode?mk_i:ci)){ mx=x; my=y; } }
  tmx=mx; tmy=my; jh_fill(mx-3,my-3,7,7,BG); frame(mx-3,my-3,7,7,1,TXT); jh_fill(mx-1,my-1,3,3,TRACE);
  tr_on=2; }
static void chart(void){
  jh_fill(CX,CY,CW,CH,BG); tr_on=0; tmx=-1;
  if(!have_data){ ctext(CX+CW/2,CY+70,"MEASURING...",2,TXT,BG); return; }
  if(view) chart_smith(0); else chart_swr(0); }
static void chart_refresh(void){ if(tr_on==(view?2:1)){ if(view) chart_smith(1); else chart_swr(1); } else chart(); }
static void readout(void){
  char t[44]; char *e;
  if(toast_on) return;
  if(!have_data){ jh_fill(0,184,236,56,BG); return; }
  if(!cal_on){ line_at(2,186,232,"NOT CALIBRATED",WARN); line_at(2,200,232,"PRESS CALIBRATE FOR ACCURATE",TXT); line_at(2,214,232,"SWR AND IMPEDANCE",TXT);
    line_at(2,228,232,B(cur)->f1>900000?"ABOVE 900 MHZ: LESS ACCURATE":"",DIM); return; }
  int best=0; float bv=1e9f; for(int i=0;i<JNPT;i++){ float v=swr_at(i); if(v<bv){ bv=v; best=i; } }
  { int bi=-1; float bb=1e9f; for(int i=0;i<JNPT;i++) if(in_band(i)){ float v=swr_at(i); if(v<bb){ bb=v; bi=i; } } if(bi>=0 && bb<=bv+0.1f){ bv=bb; best=bi; } }
  uint32_t bf=pt_khz(best), q=sw1-sw0>20000?10:1;
  if(bv>=10.f) line_at(2,186,232,"NO MATCH IN THIS RANGE",WARN);
  else { e=put_s(t,"BEST SWR "); e=put_fix2(e,bv); e=put_s(e," AT "); e=put_mhz(e,bf-bf%q); put_s(e," MHZ"); line_at(2,186,232,t,ACC); }
  int ci=cur<NB?(int)((float)(JNPT-1)*(float)(B(cur)->f0/2+B(cur)->f1/2-sw0)/(float)(sw1-sw0)+0.5f):JNPT/2, zi=mk_mode?mk_i:ci;
  float gr,gi; jh_gamma(zi,&gr,&gi); float den=(1.f-gr)*(1.f-gr)+gi*gi; float zr=den>1e-9f?50.f*(1.f-gr*gr-gi*gi)/den:9999.f, zx=den>1e-9f?100.f*gi/den:0.f; if(zr<0) zr=0;
  if(mk_mode){ uint32_t mf=pt_khz(mk_i); e=put_s(t,"MARKER "); e=put_mhz(e,mf-mf%q); put_s(e," MHZ"); line_at(2,200,232,t,TXT); e=put_s(t,"SWR "); e=put_fix2(e,swr_at(mk_i)); e=put_s(e,"  Z "); }
  else { e=put_s(t,"CENTRE SWR "); e=put_fix2(e,swr_at(ci)); line_at(2,200,232,t,TXT); e=put_s(t,"Z "); }
  if(zr>2000.f||zx>2000.f||zx<-2000.f) e=put_s(e,"OVER 2K"); else { e=put_u(e,(uint32_t)(zr+0.5f)); e=put_s(e,zx<0?" -J":" +J"); put_u(e,(uint32_t)((zx<0?-zx:zx)+0.5f)); }
  line_at(2,214,232,t,TXT);
  if(cur<NB && !mk_mode){ const char *h= bv>=10.f ? (gr>0.5f?"LOOKS OPEN / NOTHING CONNECTED":gr<-0.5f?"LOOKS LIKE A SHORT":"ANTENNA FAR OFF THIS BAND")
                         : bf<B(cur)->f0?"BELOW BAND: SHORTEN IT":bf>B(cur)->f1?"ABOVE BAND: LENGTHEN IT":"IN BAND";
    line_at(2,228,232,h,(bv<10.f && bf>=B(cur)->f0 && bf<=B(cur)->f1)?ACC:WARN); }
  else line_at(2,228,232,"",TXT); }
static void toast(const char *a, const char *b, uint16_t c){ jh_fill(0,184,236,56,BG); jh_text(2,188,a,1,c,BG); if(b) jh_text(2,204,b,1,TXT,BG); toast_on=3; }   /* stays for 3 sweeps */
static void band_draw(void){
  jh_fill(0,0,JW,JH,BG); header(); chart(); readout();
  for(int i=0;i<6;i++) side_item(i); }
static void band_open(int i){
  cur=i; sweep_range(i); have_data=0; mk_mode=0; cal_step=0; toast_on=0; view=0;
  cal_on=band_load(i); if(!cal_on) jh_cal_clear();
  jh_sweep(sw0*1000u,sw1*1000u); }

/* ---------- custom range keypad ---------- */
static char fld[2][10]; static int fsel;
static const char *key_lbl[16]={"7","8","9","DEL","4","5","6","START","1","2","3","STOP",".","0","OK","BACK"};
static rect_t key_rect(int i){ rect_t r={(int16_t)(4+(i%4)*79),(int16_t)(62+(i/4)*44),75,40}; return r; }
static void custom_fields(void){
  for(int f=0;f<2;f++){ int x=4+f*158; jh_fill(x,20,154,36,f==fsel?PANEL:BG); frame(x,20,154,36,f==fsel?2:1,f==fsel?FOCUS:EDGE);
    jh_text(x+6,23,f?"STOP MHZ":"START MHZ",1,DIM,f==fsel?PANEL:BG); jh_text(x+6,35,fld[f][0]?fld[f]:"-",2,TXT,f==fsel?PANEL:BG); } }
static void custom_draw(void){ jh_fill(0,0,JW,JH,BG); jh_text(4,4,"CUSTOM RANGE",1,ACC,BG); jh_text(100,4,"0.001 TO 2700 MHZ",1,DIM,BG); custom_fields(); for(int i=0;i<16;i++) button(key_rect(i),key_lbl[i],0,i==focus,0); }
static uint32_t parse_khz(const char *s){ uint32_t w=0, f=0; int d=0, dot=0; for(;*s;s++){ if(*s=='.'){ dot=1; continue; } if(!dot) w=w*10+(uint32_t)(*s-'0'); else if(d<3){ f=f*10+(uint32_t)(*s-'0'); d++; } } while(d<3){ f*=10; d++; } return w*1000+f; }

/* ---------- menu ---------- */
#define NMENU 10
static rect_t menu_rect(int i){ rect_t r={4,(int16_t)(16+i*22),312,20}; return r; }
static void menu_item(int i){
  char t[48]; const char *l=t; char *e;
  switch(i){
    case 0: e=put_s(t,"REGION: "); put_s(e,region?"EU":"US"); break;
    case 1: l=wide?"MARGIN: WIDE":"MARGIN: NORMAL"; break;
    case 2: { static const char *cn[3]={"SI5351 (V3.3 AND OLDER)","MS5351 (V3.6 / V3.7)","SWC5351"}; e=put_s(t,"CLOCK CHIP: "); put_s(e,cn[jh_clock()]); } break;
    case 3: l="CLEAR SAVED CALIBRATIONS"; break;
    case 4: l="TOUCH CALIBRATION"; break;
    case 5: l="TOUCH TEST"; break;
    case 6: { unsigned mv=jh_batt_mv(); e=put_s(t,"BATTERY: "); if(mv<2000) put_s(e,"NO READING"); else { e=put_u(e,mv/1000); *e++='.'; e=put_u(e,(mv%1000)/100); e=put_u(e,(mv%100)/10); put_s(e," V"); } } break;
    case 7: l=jh_dfu_available()?"FIRMWARE UPDATE MODE (DFU)":"FIRMWARE UPDATE: USE BOOT0 PADS"; break;
    case 8: l="ABOUT"; break;
    default: l="BACK"; }
  rect_t r=menu_rect(i); jh_fill(r.x,r.y,r.w,r.h,PANEL); frame(r.x,r.y,r.w,r.h,i==focus?2:1,i==focus?FOCUS:EDGE); jh_text(r.x+8,r.y+5,l,1,TXT,PANEL); }
static void menu_draw(void){ jh_fill(0,0,JW,JH,BG); jh_text(4,4,"MENU",1,ACC,BG); for(int i=0;i<NMENU;i++) menu_item(i); }
static void about_draw(void){
  jh_fill(0,0,JW,JH,BG); jh_text(4,4,"JOAT SDR ANTENNA ANALYZER",1,ACC,BG);
  jh_text(4,22,"FOR NANOVNA-H  " JOAT_VERSION,1,TXT,BG);
  jh_text(4,40,"MEASUREMENT CORE: NANOVNA-D",1,TXT,BG); jh_text(4,52,jh_core_version(),1,DIM,BG);
  jh_text(4,64,"BY DISLORD, BASED ON NANOVNA BY EDY555",1,DIM,BG);
  jh_text(4,82,"FREE SOFTWARE UNDER THE GNU GPL V3.",1,TXT,BG);
  jh_text(4,94,"SOURCE: J0AT.COM/FIRMWARE",1,DIM,BG);
  jh_text(4,112,"NOT MADE OR SUPPORTED BY THE NANOVNA",1,DIM,BG); jh_text(4,124,"MAKERS. USE AT YOUR OWN RISK.",1,DIM,BG);
  jh_text(4,220,"TOUCH OR PRESS TO GO BACK",1,WARN,BG); }

/* ---------- splash ---------- */
extern const int16_t logo_joat[][4], logo_sdr[][4]; extern const int logo_joat_n, logo_sdr_n;
static void logo(const int16_t c[][4], int n, int ox, int oy){      /* logo cells are in 1/5 px */
  for(int i=0;i<n;i++) jh_fill(ox+(c[i][0]+20)/5,oy+(c[i][1]+20)/5,c[i][2]/5,c[i][3]/5,SHADOW);
  for(int i=0;i<n;i++) jh_fill(ox+c[i][0]/5,oy+c[i][1]/5,c[i][2]/5,c[i][3]/5,BG);
  for(int i=0;i<n;i++) jh_fill(ox+c[i][0]/5,oy+c[i][1]/5,(c[i][2]-9)/5,(c[i][3]-9)/5,WHITE); }

/* ---------- navigation ---------- */
static int nitems(void){ return screen==S_HOME?NPG+4:screen==S_GROUP?grp_n[grp]+1:screen==S_BAND?6:screen==S_MENU?NMENU:screen==S_CUSTOM?16:1; }
static rect_t item_rect(int i){ return screen==S_HOME?home_rect(i):screen==S_GROUP?grp_rect(i):screen==S_BAND?side_rect(i):screen==S_MENU?menu_rect(i):key_rect(i); }
static void item_draw(int i){ if(screen==S_HOME) home_item(i); else if(screen==S_GROUP) grp_item(i); else if(screen==S_BAND) side_item(i); else if(screen==S_MENU) menu_item(i); else if(screen==S_CUSTOM) button(key_rect(i),key_lbl[i],0,i==focus,0); }
static void go(int s, int f){
  screen=s; focus=f; cal_step=0;
  if(s!=S_BAND) jh_sweep_stop();
  if(s==S_HOME) home_draw(); else if(s==S_GROUP) grp_draw(); else if(s==S_BAND) band_draw(); else if(s==S_MENU) menu_draw(); else if(s==S_CUSTOM) custom_draw(); else about_draw(); }
static void settings_load(void){ region=jh_setting(0)&1; wide=jh_setting(1)&1; }

static void activate(int i){
  if(screen==S_HOME){
    if(i<NPG){ int k=page_list[pg][i]; if(k==G_MESH||k==G_RFID){ grp=k==G_MESH?0:1; go(S_GROUP,0); } else { band_open(k); go(S_BAND,0); } return; }
    int j=i-NPG;
    if(j==0){ pg=(pg+2)%3; go(S_HOME,NPG+0); }
    else if(j==3){ pg=(pg+1)%3; go(S_HOME,NPG+3); }
    else if(j==1){ fld[0][0]=fld[1][0]=0; fsel=0; go(S_CUSTOM,0); }
    else go(S_MENU,0);
    return; }
  if(screen==S_GROUP){ if(i<grp_n[grp]){ band_open(grp_first[grp]+i); go(S_BAND,0); } else { int p=home_band_pos(grp?G_RFID:G_MESH); go(S_HOME,p<0?0:p); } return; }
  if(screen==S_BAND){
    if(cal_step){ return; }
    if(i==0){ view^=1; mk_mode=mk_mode?1:0; side_item(0); side_item(1); chart(); readout(); }
    else if(i==1){ if(view) smith_i=(smith_i+1)%3; else scale_i=(scale_i+1)%4; side_item(1); chart(); readout(); }
    else if(i==2){ if(!cal_on||!have_data){ toast("CALIBRATE FIRST,","THEN USE THE MARKER",WARN); return; }
      mk_mode=(mk_mode+1)%3; if(mk_mode==1){ float bv=1e9f; for(int k=0;k<JNPT;k++){ float v=swr_at(k); if(v<bv){ bv=v; mk_i=k; } } }
      side_item(2); toast_on=0; chart(); readout(); }
    else if(i==3){ mk_mode=0; side_item(2); cal_step=1; jh_sweep_stop(); side_item(3); toast("FIT THE OPEN STANDARD,","THEN PRESS OK OR TOUCH",JRGB(255,190,0)); }
    else if(i==4){
      static int armed;
      if(((saved_mask>>cur)&1) && armed!=cur+1){ armed=cur+1; toast("SAVED. PRESS SAVE AGAIN","TO CLEAR THIS BAND'S CAL",WARN); return; }
      if(((saved_mask>>cur)&1)){ armed=0; int e=band_clear(cur); if(!e){ saved_mask&=~(1u<<cur); cal_on=0; jh_cal_clear(); }
        header(); toast(e?"CLEAR FAILED":"CALIBRATION CLEARED",0,e?WARN:ACC); return; }
      armed=0;
      if(!cal_on){ toast("NOTHING TO SAVE YET:","CALIBRATE THIS BAND FIRST",WARN); return; }
      jh_sweep_stop(); int e=band_save(cur); jh_sweep(sw0*1000u,sw1*1000u);
      if(!e) saved_mask|=1u<<cur; header(); toast(e?"SAVE FAILED":"SAVED - KEPT AFTER POWER OFF",0,e?WARN:ACC); }
    else { int g=grp_of(cur);
      if(g>=0){ grp=g; go(S_GROUP,cur-grp_first[g]); }
      else if(cur>=NB) go(S_HOME,NPG+1);
      else { int p=home_band_pos(cur); go(S_HOME,p<0?0:p); } }
    return; }
  if(screen==S_MENU){
    if(i==0){ region^=1; jh_setting_set(0,region); refresh_saved_mask(); menu_item(0); }
    else if(i==1){ wide^=1; jh_setting_set(1,wide); refresh_saved_mask(); menu_item(1); }
    else if(i==2){ jh_clock_set((jh_clock()+1)%3); menu_item(2); }
    else if(i==3){ static int armed; if(!armed){ armed=1; rect_t r=menu_rect(3); jh_fill(r.x+1,r.y+1,r.w-2,r.h-2,PANEL); jh_text(r.x+8,r.y+5,"PRESS AGAIN TO CLEAR ALL",1,WARN,PANEL); return; }
      armed=0; int e=0; for(int p=0;p<(NB+1+2)/3;p++){ uint8_t *b=jh_scratch(); for(int k=0;k<2048;k++) b[k]=0xFF; e|=jh_page_write(p,b); } saved_mask=0;
      rect_t r=menu_rect(3); jh_fill(r.x+1,r.y+1,r.w-2,r.h-2,PANEL); jh_text(r.x+8,r.y+5,e?"CLEAR FAILED":"ALL CALIBRATIONS CLEARED",1,e?WARN:ACC,PANEL); }
    else if(i==4){ jh_touch_cal(); go(S_MENU,4); }
    else if(i==5){ jh_touch_test(); go(S_MENU,5); }
    else if(i==6) menu_item(6);
    else if(i==7){ if(jh_dfu_available()) jh_dfu(); }
    else if(i==8) go(S_ABOUT,0);
    else go(S_HOME,NPG+2);
    return; }
  if(screen==S_ABOUT){ go(S_MENU,8); return; }
  if(screen==S_CUSTOM){
    char *f=fld[fsel]; int n=0; while(f[n]) n++;
    const char *k=key_lbl[i];
    if(k[0]>='0'&&k[0]<='9'&&k[1]==0){ if(n<8){ f[n]=k[0]; f[n+1]=0; } }
    else if(k[0]=='.'&&k[1]==0){ int dot=0; for(int j=0;j<n;j++) if(f[j]=='.') dot=1; if(!dot&&n<8){ f[n]='.'; f[n+1]=0; } }
    else if(i==3){ if(n) f[n-1]=0; }
    else if(i==7) fsel=0; else if(i==11) fsel=1;
    else if(i==15){ go(S_HOME,NPG+1); return; }
    else if(i==14){ uint32_t a=parse_khz(fld[0]), b=parse_khz(fld[1]);
      if(a<1||b>2700000||b<=a){ jh_fill(4,4,312,12,BG); jh_text(4,4,"NEED 0.001 <= START < STOP <= 2700",1,WARN,BG); return; }
      custom.f0=a; custom.f1=b; band_open(NB); go(S_BAND,0); return; }
    custom_fields(); return; }
}

void ju_event(int ev, int x, int y){
  if(screen==S_ABOUT){ go(S_MENU,8); return; }
  if(screen==S_BAND && cal_step && (ev==JE_OK || ev==JE_TOUCH)){
    if(ev==JE_TOUCH && hit(side_rect(5),x,y)){ cal_step=0; side_item(3); toast_on=0; jh_sweep(sw0*1000u,sw1*1000u); return; }   /* BACK cancels */
    toast(cal_step==1?"MEASURING OPEN...":cal_step==2?"MEASURING SHORT...":"MEASURING LOAD...",0,TXT);
    if(cal_step==1) jh_cal_clear();
    jh_cal_measure(cal_step==1?0:cal_step==2?1:2);
    if(++cal_step<=3){ side_item(3); toast(cal_step==2?"FIT THE SHORT STANDARD,":"FIT THE LOAD (50 OHM),","THEN PRESS OK OR TOUCH",JRGB(255,190,0)); return; }
    jh_cal_finish(); cal_step=0; cal_on=1; saved_cur=0; side_item(3); header();
    toast("CALIBRATION DONE.","PRESS SAVE TO KEEP IT",ACC);
    jh_sweep(sw0*1000u,sw1*1000u); return; }
  if(screen==S_BAND && cal_step && ev==JE_LEFT){ cal_step=0; side_item(3); toast_on=0; jh_sweep(sw0*1000u,sw1*1000u); return; }
  if(screen==S_BAND && have_data && cal_on){
    if(ev==JE_TOUCH && x>=PX && x<PX+PW && y>=CY && y<CY+CH){
      int best=-1;
      if(!view){ best=((x-PX)*(JNPT-1)+(PW-1)/2)/(PW-1); if(best<0) best=0; if(best>JNPT-1) best=JNPT-1; }
      else if(tr_on==2){ int bd=0x7FFFFFFF; for(int k=0;k<JNPT;k++){ int dx=tx[k]-x, dy=ty[k]-y, d=dx*dx+dy*dy; if(d<bd){ bd=d; best=k; } } }
      if(best>=0){ int of=focus; mk_i=best; mk_mode=1; focus=2; if(of!=2) side_item(of); side_item(2); toast_on=0; chart_refresh(); readout(); }
      return; }
    if(mk_mode==1 && focus==2 && (ev==JE_LEFT||ev==JE_RIGHT)){ mk_i+=ev==JE_LEFT?-1:1; if(mk_i<0) mk_i=0; if(mk_i>JNPT-1) mk_i=JNPT-1; chart_refresh(); readout(); return; } }
  int n=nitems(), old=focus;
  if(ev==JE_LEFT) focus=(focus+n-1)%n;
  else if(ev==JE_RIGHT) focus=(focus+1)%n;
  else if(ev==JE_OK) activate(focus);
  else if(ev==JE_TOUCH){ for(int i=0;i<n;i++) if(hit(item_rect(i),x,y)){ focus=i; if(old!=i){ item_draw(old); item_draw(i); } activate(i); return; } return; }
  if(focus!=old){ item_draw(old); item_draw(focus); } }

void ju_sweep_done(void){
  if(screen!=S_BAND || cal_step) return;
  int first=!have_data; have_data=1;
  if(first){ header(); chart(); } else chart_refresh();
  if(toast_on && cal_step==0 && --toast_on==0) jh_fill(0,184,236,56,BG);
  readout(); }
void ju_tick(void){ if(screen==S_HOME) batt_draw(); }
int ju_sweeping(void){ return screen==S_BAND && !cal_step; }
void ju_init(void){
  settings_load(); refresh_saved_mask();
  jh_fill(0,0,JW,JH,BG);
  logo(logo_joat,logo_joat_n,22,8); logo(logo_sdr,logo_sdr_n,64,86);
  ctext(JW/2,170,"ANTENNA ANALYZER",2,ACC,BG);
  ctext(JW/2,196,"NANOVNA-H  -  " JOAT_VERSION,1,DIM,BG);
  ctext(JW/2,212,"BASED ON NANOVNA-D BY DISLORD (GPL-3)",1,DIM,BG);
  jh_delay(3000);
  pg=0; go(S_HOME,0); }
