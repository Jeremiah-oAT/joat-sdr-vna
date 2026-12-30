/* ---------- SIGINT + FOX HUNT: receive only, antenna on port 2 ----------
   Included by ui.c. SIGINT steps the receiver over a wide range and lists what stands out of the noise. The receiver
   hears a few hundred kHz at a time, so the step is 100-200 kHz where signals are narrow and 1 MHz above 1 GHz in ALL.
   Levels are in half dB of ADC power. Floor = 20th percentile of about 256 neighbouring points. Each peak is checked
   again with the LO on the other side, which removes images 90 MHz away. FOX HUNT stays on one frequency. */
int (*ui_rx_sweep_hook)(unsigned khz,unsigned st,int n,uint8_t*out);
int (*ui_rx_hook)(unsigned khz,int side,int gain,int mode,float*db,float*noise);   /* mode 0 quick, 1 narrow (21 kHz), 2 wide peak */
typedef struct { const char*name; uint32_t f0,f1,st; } sgr_t;
static const sgr_t sgr[6]={{"ALL",25000u,6000000u,200u},{"118-174",118000u,174000u,100u},{"400-512",400000u,512000u,100u},
  {"300-930",300000u,930000u,200u},{"2.4 GHZ",2400000u,2500000u,200u},{"5 GHZ",5150000u,5925000u,500u}};
#define SGMAX 10240
#define SGCOL 192
#define SGX 14
#define SGY 62
#define SGH 140
#define SGROW 6
#define NPK 16
static uint8_t sg_cur[SGMAX] __attribute__((section(".ram2"))), sg_base[SGMAX] __attribute__((section(".ram2")));
typedef struct { uint32_t f; uint8_t ex, ok; } spk_t;
static struct { uint32_t f; uint8_t ex, foc; } sg_rd[SGROW];      /* what is on the screen now */
static struct { uint32_t f; uint8_t real, left; } sg_seen[32]; static int sg_sn;   /* image check results, good for a few passes */
static spk_t sg_pk[NPK]; static uint8_t sg_col[SGCOL];
static int sg_r, sg_i, sg_blk, sg_hold, sg_thr=1, sg_learn, sg_pass, sg_err, sg_clip, sg_npk; static uint32_t sg_t0, sg_ms;   /* learn: 0 off, 1-2 passes to go + 10, 1 on */
static const uint8_t sg_thr_db[4]={8,12,18,25};
static int sg_n(void){ return sg_r?(int)((sgr[sg_r].f1-sgr[sg_r].f0)/sgr[sg_r].st)+1:4875+5001; }
static uint32_t sg_khz(int i){ if(sg_r) return sgr[sg_r].f0+(uint32_t)i*sgr[sg_r].st; return i<4875?25000u+(uint32_t)i*200u:1000000u+(uint32_t)(i-4875)*1000u; }
static uint32_t sg_step_at(uint32_t f){ return sg_r?sgr[sg_r].st:f<1000000u?200u:1000u; }
static uint32_t sg_rad(uint32_t f){ return f<1000000u?600u:f<2300000u?3000u:20000u; }      /* peaks closer than this are one signal */
static int sg_nb(void){ int b=sg_n()/256; return b<1?1:b; }
static int sg_b0(int b){ return (int)((long)sg_n()*b/sg_nb()); }
static uint8_t sg_q(float db){ int v=(int)(db*2.f+0.5f); return (uint8_t)(v<0?0:v>255?255:v); }
typedef struct { uint32_t a,b; uint8_t reg; const char*n; } svc_t;       /* kHz; reg 1 US, 2 EU, 3 both. First match wins. */
static const svc_t svc[]={{26960,27410,3,"CB"},{28000,29700,3,"10M HAM"},{50000,54000,3,"6M HAM"},{87500,108000,3,"FM RADIO"},{108000,137000,3,"AIRBAND"},
  {144000,148000,1,"2M HAM"},{144000,146000,2,"2M HAM"},{151820,154600,1,"VHF / MURS"},{156000,162025,3,"MARINE / VHF"},{162390,162560,1,"NOAA WX"},{137000,174000,3,"VHF RADIO"},
  {174000,216000,1,"TV"},{174000,240000,2,"DAB RADIO"},{222000,225000,1,"1.25M HAM"},{314000,316000,1,"315 REMOTES"},{225000,400000,3,"MIL AIR"},
  {433050,434790,3,"433 ISM"},{446000,446200,2,"PMR446"},{462540,462740,1,"FRS / GMRS"},{467540,467740,1,"FRS / GMRS"},{420000,450000,1,"70CM HAM"},{430000,440000,2,"70CM HAM"},
  {400000,470000,3,"UHF RADIO"},{470000,608000,1,"TV"},{470000,694000,2,"TV"},{614000,698000,1,"CELL"},{694000,790000,2,"CELL"},{698000,806000,1,"CELL / SAFETY"},{806000,894000,1,"CELL / RADIO"},
  {863000,870000,2,"868 ISM"},{790000,960000,2,"CELL"},{902000,928000,1,"915 ISM"},{1088000,1092000,3,"ADS-B"},{960000,1215000,3,"AVIATION"},{1240000,1300000,3,"23CM HAM"},
  {1559000,1610000,3,"GPS / GNSS"},{1710000,2200000,3,"CELL / DECT"},{2400000,2484000,3,"WIFI / BT"},{2484000,2700000,3,"CELL"},{3300000,4000000,3,"5G CELL"},{5150000,5925000,3,"5 GHZ WIFI"},{5925000,6400000,3,"WIFI 6E"},{0,0,0,0}};
static const char* sg_svc(uint32_t f){ for(const svc_t*s=svc;s->n;s++) if(f>=s->a&&f<=s->b&&(s->reg&(region?2:1))) return s->n; return ""; }
static char* put_f3(char*e,uint32_t khz){ e=put_u(e,khz/1000u); *e++='.'; *e++=(char)('0'+khz/100u%10u); *e++=(char)('0'+khz/10u%10u); *e++=(char)('0'+khz%10u); return e; }
static void sg_side(int i){
  static const char*tl[4]={"+8 DB","+12 DB","+18 DB","+25 DB"};
  if(i==0) button(side_rect(0),"RANGE",sgr[sg_r].name,2,i==focus,0);
  else if(i==1) button(side_rect(1),"IGNORE ROOM",sg_learn>1?"LEARNING":sg_learn?"ON":"OFF",2,i==focus,0);
  else if(i==2) button(side_rect(2),"HOLD PEAKS",sg_hold?"ON":"OFF",2,i==focus,0);
  else if(i==3) button(side_rect(3),"SHOW ABOVE",tl[sg_thr],2,i==focus,0);
  else if(i==4) button(side_rect(4),"FOX HUNT","ONE FREQ",2,i==focus,0);
  else button(side_rect(5),"BACK",0,3,i==focus,0); }
static rect_t sg_rowr(int k){ rect_t r={10,(int16_t)(244+k*34),590,32}; return r; }
static void sg_row(int k){ rect_t r=sg_rowr(k); int f=focus==6+k; char t[24]; char*e;
  gfx_fill(r.x,r.y,r.w,r.h,k<sg_npk?PANEL:BG); 
  if(k<sg_npk){ const spk_t*p=&sg_pk[k];
    e=put_f3(t,p->f); *e=0; gfx_text(20,r.y+6,t,3,ACC,PANEL);
    *t='+'; e=put_u(t+1,p->ex/2u); e=put_s(e," DB"); *e=0; gfx_text(190,r.y+6,t,3,p->ex>=70?WARN:TXT,PANEL);
    int w=p->ex*110/120; if(w>110) w=110; gfx_fill(320,r.y+9,110,14,GRID); gfx_fill(320,r.y+9,w,14,p->ex>=70?WARN:TRACE);
    gfx_text(440,r.y+9,sg_svc(p->f),2,DIM,PANEL); }
  if(f) gfx_frame(r.x,r.y,r.w,r.h,2,FOCUS); }
static void sg_rows(void){ for(int k=0;k<SGROW;k++){ uint32_t f=k<sg_npk?sg_pk[k].f:0; uint8_t x=k<sg_npk?sg_pk[k].ex:0, o=focus==6+k;
    if(sg_rd[k].f!=f||sg_rd[k].ex/2!=x/2||sg_rd[k].foc!=o){ sg_row(k); sg_rd[k].f=f; sg_rd[k].ex=x; sg_rd[k].foc=o; } } }
static void sg_status(void){ char t[64]; char*e;
  gfx_fill(10,452,590,24,BG);
  if(sg_err){ gfx_text(14,456,"RECEIVER ERROR - NO SAMPLES",2,WARN,BG); return; }
  if(sg_clip){ gfx_text(14,456,"STRONG SIGNAL CLOSE BY - RECEIVER OVERLOADED",2,WARN,BG); return; }
  if(sg_learn>1){ gfx_text(14,456,"LEARNING THIS ROOM. KEEP YOUR TARGET OFF.",2,WARN,BG); return; }
  if(!sg_pass){ gfx_text(14,456,"FIRST PASS...",2,DIM,BG); return; }
  e=put_s(t,sg_npk?"TAP A SIGNAL TO HUNT IT":"NOTHING ABOVE THE LIMIT"); 
  if(sg_ms){ e=put_s(e,"   PASS "); e=put_u(e,sg_ms/1000u); *e++='.'; *e++=(char)('0'+sg_ms/100u%10u); e=put_s(e," S"); }
  *e=0; gfx_text(14,456,t,2,DIM,BG); }
static uint8_t sg_drawn[SGCOL]; 
static void sg_bar(int c);
static void sg_bar_new(int c){ if(sg_drawn[c]!=sg_col[c]) sg_bar(c); }
static void sg_bar(int c){ sg_drawn[c]=sg_col[c]; int h=sg_col[c]*SGH/100; if(h>SGH) h=SGH; int x=SGX+c*3;          /* full height = +50 dB */
  gfx_fill(x,SGY,3,SGH-h,BG); int ty=SGY+SGH-sg_thr_db[sg_thr]*2*SGH/100; if(h<SGH-(ty-SGY)) gfx_fill(x,ty,3,1,GRID);
  gfx_fill(x,SGY+SGH-h,3,h,sg_col[c]>=2*sg_thr_db[sg_thr]?WARN:TRACE); }
static void sg_axis(void){ char t[20]; char*e; gfx_fill(10,SGY+SGH+4,590,26,BG);
  e=put_mhz(t,sgr[sg_r].f0); *e=0; gfx_text(SGX,SGY+SGH+8,t,2,DIM,BG);
  if(!sg_r) gfx_text(SGX+95*3-12,SGY+SGH+8,"1000",2,DIM,BG);
  e=put_mhz(t,sgr[sg_r].f1); e=put_s(e," MHZ"); *e=0; gfx_text(SGX+SGCOL*3-gfx_textw(t,2),SGY+SGH+8,t,2,DIM,BG); }
static void sg_reset(void){ sg_i=0; sg_blk=0; sg_pass=0; sg_npk=0; sg_err=0; sg_clip=0; sg_ms=0; sg_t0=ui_ms_hook?ui_ms_hook():0; for(int c=0;c<SGCOL;c++) sg_col[c]=0; for(int k=0;k<32;k++) sg_seen[k].left=0; }
static void sg_draw(void){
  gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"SIGINT",4,ACC,BG);
  gfx_text(180,8,"ANTENNA ON PORT 2",2,DIM,BG); gfx_text(180,28,"RECEIVE ONLY - NOTHING IS TRANSMITTED",2,DIM,BG);
  gfx_frame(SGX-2,SGY-2,SGCOL*3+4,SGH+4,1,EDGE);
  for(int c=0;c<SGCOL;c++) sg_bar(c);
  sg_axis(); for(int k=0;k<SGROW;k++) sg_rd[k].f=1; sg_rows(); for(int i=0;i<6;i++) sg_side(i); sg_status(); }
static void sg_sort(void){ for(int i=1;i<sg_npk;i++){ spk_t p=sg_pk[i]; int j=i; while(j&&sg_pk[j-1].ex<p.ex){ sg_pk[j]=sg_pk[j-1]; j--; } sg_pk[j]=p; } }
static void sg_add(uint32_t f,uint8_t ex){ uint32_t rad=sg_rad(f);
  for(int k=0;k<sg_npk;k++){ uint32_t d=f>sg_pk[k].f?f-sg_pk[k].f:sg_pk[k].f-f; if(d<=rad){ if(!sg_hold||ex>sg_pk[k].ex){ sg_pk[k].ex=ex; sg_pk[k].f=f; } sg_pk[k].ok=1; return; } }
  if(sg_npk<NPK) sg_npk++; else if(sg_pk[NPK-1].ex>=ex) return;
  sg_pk[sg_npk-1].f=f; sg_pk[sg_npk-1].ex=ex; sg_pk[sg_npk-1].ok=1; }
static int sg_known(uint32_t f){ for(int k=0;k<32;k++){ if(!sg_seen[k].left) continue; uint32_t d=f>sg_seen[k].f?f-sg_seen[k].f:sg_seen[k].f-f; if(d<=2u*sg_step_at(f)) return sg_seen[k].real; } return -1; }
static void sg_note(uint32_t f,int real){ sg_seen[sg_sn].f=f; sg_seen[sg_sn].real=(uint8_t)real; sg_seen[sg_sn].left=real?8:3; sg_sn=(sg_sn+1)&31; }
static void sg_block(int a,int b){             /* points a..b-1 are fresh */
  uint16_t h[256]; for(int i=0;i<256;i++) h[i]=0;
  for(int i=a;i<b;i++) h[sg_cur[i]]++;
  int fl=0, s=0, want=(b-a)/5; while(fl<255&&(s+=h[fl])<=want) fl++;
  int thr=2*sg_thr_db[sg_thr], n=sg_n(); uint32_t fa=sg_khz(a), fb=sg_khz(b-1);
  #define SGEX(i) ({ int x_=(int)sg_cur[i]-fl; if(sg_learn==1){ int y_=(int)sg_cur[i]-(int)sg_base[i]; if(y_<x_) x_=y_; } x_<0?0:x_; })
  if(sg_learn<2) for(int k=0;k<sg_npk;k++) if(sg_pk[k].f>=fa&&sg_pk[k].f<=fb) sg_pk[k].ok=0;
  uint32_t got[6]; int ng=0;
  if(sg_learn<2) while(ng<6){ int bi=-1, bx=thr-1;
    for(int i=a;i<b;i++){ int x=SGEX(i); if(x<=bx) continue; uint32_t f=sg_khz(i), r=sg_rad(f); int near=0; for(int k=0;k<ng;k++){ uint32_t d=f>got[k]?f-got[k]:got[k]-f; if(d<=r) near=1; } if(!near){ bx=x; bi=i; } }
    if(bi<0) break;
    uint32_t f=sg_khz(bi); got[ng++]=f; int real=sg_known(f), look=real<0;
    if(!look){} else if(f>=70000u){ real=0;                   /* the image is only there with the LO above; short bursts get three chances */
      for(int k=0;k<3&&!real;k++){ float v,nz; int e=ui_rx_hook(f,1,3,2,&v,&nz); if(e==3||(e==0&&(int)sg_q(v)-fl>=(thr>12?thr-8:4))) real=1; else if(e&&e!=3) break; } }
    else { real=1; float v,nz; int e=ui_rx_hook(f+89980u,0,3,2,&v,&nz);              /* too low for that: is the same thing 90 MHz up? */
      if((e==0||e==3)&&(int)sg_q(v)>=(int)sg_cur[bi]-16) real=0; }
    if(look) sg_note(f,real);
    if(real) sg_add(f,(uint8_t)bx);
    else for(int i=a;i<b;i++){ uint32_t q=sg_khz(i), d=q>f?q-f:f-q; if(d<=sg_rad(f)&&sg_cur[i]>fl) sg_cur[i]=(uint8_t)fl; } }   /* image: off the chart too */
  if(sg_learn<2) for(int k=0;k<sg_npk;k++) if(!sg_pk[k].ok){              /* not heard this time */
    if(sg_hold) sg_pk[k].ok=1; else if(sg_pk[k].ex<thr+12){ sg_pk[k]=sg_pk[--sg_npk]; k--; } else { sg_pk[k].ex-=12; sg_pk[k].ok=1; } }
  for(int c=a*SGCOL/n;c<=(b-1)*SGCOL/n;c++){ int m=0, i0=c*n/SGCOL, i1=(c+1)*n/SGCOL; if(i1<=i0) i1=i0+1; if(i0<a) i0=a; if(i1>b) i1=b;
    for(int i=i0;i<i1;i++){ int x=SGEX(i); if(x>m) m=x; }
    if(sg_hold&&m<sg_col[c]) m=sg_col[c];
    sg_col[c]=(uint8_t)m; sg_bar_new(c); }
  if(sg_learn<2){ sg_sort(); sg_rows(); } }
static void sg_step(void){
  { int end=sg_b0(sg_blk+1), n=end-sg_i; if(n>24) n=24;                /* one run: same step, one block, about 20 ms so that touch stays quick */
    uint32_t f=sg_khz(sg_i), st=sg_step_at(f); if(!sg_r&&sg_i<4875&&sg_i+n>4875) n=4875-sg_i;
    int e=ui_rx_sweep_hook(f,st,n,sg_cur+sg_i);
    if(e&&e!=3){ if(!sg_err){ sg_err=1; sg_status(); } return; }
    if(sg_err){ sg_err=0; sg_status(); }
    if(e==3&&!sg_clip){ sg_clip=1; sg_status(); }
    if((sg_i+=n)>=end){ int a=sg_b0(sg_blk); sg_block(a,sg_i); sg_blk++;
      int x=sg_i*SGCOL*3/sg_n(); gfx_fill(SGX,SGY+SGH+4,x,2,BANDC); gfx_fill(SGX+x,SGY+SGH+4,SGCOL*3-x,2,GRID);
      if(sg_i>=sg_n()){ sg_i=0; sg_blk=0; sg_pass=1; for(int k=0;k<32;k++) if(sg_seen[k].left) sg_seen[k].left--; uint32_t t=ui_ms_hook?ui_ms_hook():0; sg_ms=t-sg_t0; sg_t0=t;
        if(sg_learn>1){ int first=sg_learn==12;                  /* loudest of two passes, plus 3 dB for flutter */
          for(int i=0;i<sg_n();i++){ int q=sg_cur[i]+6; if(q>255) q=255; if(first||q>sg_base[i]) sg_base[i]=(uint8_t)q; }
          sg_learn=first?11:1; if(sg_learn==1){ sg_npk=0; sg_rows(); sg_side(1); } }
        sg_status(); sg_clip=0; } } } }
/* ---------- FOX HUNT ---------- */
#define FXN 190
#define FXY 316
#define FXH 116
static uint32_t fx_f; static int fx_wide, fx_gset=4, fx_g=3, fx_back, fx_have, fx_cnt, fx_sig, fx_hn, fx_err; static uint8_t fx_h[FXN];   /* gset 4 = auto */
static float fx_off[4]={30.f,20.f,10.f,0.f}, fx_nz, fx_pk, fx_mx, fx_lv, fx_tr[16]; static int fx_tn, fx_low, fx_up;      /* off: dB to add at each gain, measured as the gain changes */
static void fx_reset(void){ fx_have=0; fx_cnt=0; fx_pk=0; fx_mx=-1e9f; fx_tn=0; fx_hn=0; fx_up=0; fx_low=0; fx_sig=0; fx_lv=0; for(int i=0;i<FXN;i++) fx_h[i]=0; }
static void fx_side(int i){ static const char*gl[5]={"0","1","2","3","AUTO"};
  if(i==0) button(side_rect(0),"FREQUENCY","TYPE IT",2,i==focus,0);
  else if(i==1) button(side_rect(1),"FINE TUNE","FIND CENTRE",2,i==focus,0);
  else if(i==2) button(side_rect(2),"WIDTH",fx_wide?"WIDE":"NARROW",2,i==focus,0);
  else if(i==3) button(side_rect(3),"RX GAIN",gl[fx_gset],2,i==focus,0);
  else if(i==4) button(side_rect(4),"RESET","PEAK + CHART",2,i==focus,0);
  else button(side_rect(5),"BACK",0,3,i==focus,0); }
static const char fx_tip[]="HOLD AT CHEST AND TURN. WEAKEST: FOX IS BEHIND";
static int fx_mt;                              /* tenths of a second until the tip comes back */
static void fx_msg(const char*t,uint16_t c){ fx_mt=60;  gfx_fill(10,450,590,26,BG); gfx_text(14,454,t,2,c,BG); }
static void fx_col(int c){ int h=fx_h[c]*FXH/80; if(h>FXH) h=FXH; gfx_fill(SGX+c*3,FXY,3,FXH-h,BG); gfx_fill(SGX+c*3,FXY+FXH-h,3,h,TRACE); }
static void fx_show(void){ char t[24]; char*e; int v=(int)(fx_lv+0.5f); if(v<0) v=0;
  int hot=fx_have&&fx_sig;
  e=t; if(fx_have){ *e++='+'; e=put_u(e,(uint32_t)v); } else e=put_s(e,"--"); *e=0;
  gfx_fill(10,100,200,60,BG); gfx_text(14,102,t,8,hot?ACC:DIM,BG); gfx_text(210,136,"DB",3,DIM,BG);
  float a=0,b=0; int na=0,nb=0; for(int i=0;i<fx_tn&&i<16;i++){ float q=fx_tr[(fx_tn-1-i)&15]; if(i<4){ a+=q; na++; } else { b+=q; nb++; } }
  const char*s="LISTENING..."; uint16_t c=DIM;
  if(fx_have){ if(!fx_sig){ s="NO SIGNAL"; } else if(nb<4){ s="SIGNAL"; c=TXT; } else { float d=a/na-b/nb; if(d>2.f){ s="STRONGER"; c=ACC; } else if(d<-2.f){ s="WEAKER"; c=WARN; } else { s="STEADY"; c=TXT; } } }
  gfx_fill(280,104,320,30,BG); gfx_text(280,104,s,4,c,BG);
  e=put_s(t,"PEAK +"); e=put_u(e,(uint32_t)(fx_pk+0.5f)); e=put_s(e,"  GAIN "); e=put_u(e,(uint32_t)fx_g); *e=0; gfx_fill(280,144,320,18,BG); gfx_text(280,144,t,2,DIM,BG);
  int w=v*576/80; if(w>576) w=576; int p=(int)(fx_pk*576.f/80.f); if(p>573) p=573;
  uint16_t bc=v<20?BANDC:v<40?ACC:v<60?TRACE:WARN;
  gfx_fill(SGX,184,w,64,bc); gfx_fill(SGX+w,184,576-w,64,PANEL); if(p>w) gfx_fill(SGX+p,184,3,64,TXT); }
static void fx_draw(void){ char t[24]; char*e;
  gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(10,10,"FOX HUNT",4,ACC,BG); gfx_text(230,8,"ANTENNA ON PORT 2",2,DIM,BG); gfx_text(230,28,"RECEIVE ONLY",2,DIM,BG);
  e=put_f3(t,fx_f); e=put_s(e," MHZ"); *e=0; gfx_text(14,58,t,4,TXT,BG); gfx_text(24+gfx_textw(t,4),70,sg_svc(fx_f),2,DIM,BG);
  gfx_frame(SGX-2,182,580,68,1,EDGE); for(int k=0;k<=80;k+=20){ e=put_u(t,(uint32_t)k); *e=0; gfx_text(SGX+k*576/80-(k==80?22:k?10:0),256,t,2,DIM,BG); }
  gfx_text(14,290,"LAST 45 SECONDS",2,DIM,BG); gfx_frame(SGX-2,FXY-2,FXN*3+4,FXH+4,1,EDGE); for(int i=0;i<FXN;i++) fx_col(i);
  for(int i=0;i<6;i++) fx_side(i); fx_show(); fx_msg(fx_tip,DIM); fx_mt=0; }
static int fx_read(int g,float*db,float*nz){ return ui_rx_hook(fx_f,0,g,fx_wide?2:1,db,nz); }
static void fx_gain(int g,float raw,int clip){        /* change gain, and measure how much that step really is */
  float a=raw,b,n,x; if(g<0||g>3||g==fx_g) return;
  int e=0; if(!clip){ e=fx_read(fx_g,&a,&n); } if(e==0&&fx_read(g,&b,&n)==0&&!clip&&a>(fx_nz+12.f)&&b>12.f){
    if(fx_read(fx_g,&x,&n)==0&&(x-a<1.5f&&a-x<1.5f)){ float s=a-b; if(s<0)s=-s; if(s<40.f){ float d=(fx_off[fx_g]+a-b)-fx_off[g]; if(g<fx_g) for(int k=0;k<=g;k++) fx_off[k]+=d; else for(int k=0;k<=fx_g;k++) fx_off[k]-=d; } } }
  fx_g=g; fx_up=0; }
static void fx_ref(void){                     /* noise level = quietest of six spots well away from the signal: FM leaks into the bins right beside it */
  static const uint8_t k[3]={3,7,12}; uint32_t u=fx_f<1000000u?1000u:5000u; fx_nz=1e9f;
  for(int i=0;i<6;i++){ int32_t f=(int32_t)fx_f+(i&1?-1:1)*(int32_t)(k[i/2]*u); float v,n; if(f<1000||f>6355000) continue;
    if(ui_rx_hook((unsigned)f,0,fx_g,fx_wide?2:1,&v,&n)==0&&v+fx_off[fx_g]<fx_nz) fx_nz=v+fx_off[fx_g]; }
  fx_low=fx_nz<1e8f; }
static void fx_step(void){ float v,n; if(!fx_low) fx_ref(); int e=fx_read(fx_g,&v,&n);
  if(e&&e!=3){ if(!fx_err){ fx_err=1; fx_msg("RECEIVER ERROR - NO SAMPLES",WARN); } return; }
  if(fx_err){ fx_err=0; fx_msg("",DIM); }
  float c=v+fx_off[fx_g];
  if(!fx_low||c<fx_nz){ fx_nz=c; fx_low=1; }                                  /* or lower, if it ever gets quieter */
  if(c-fx_nz>fx_mx) fx_mx=c-fx_nz;
  if(fx_gset==4){ if((e==3||v>50.f)&&fx_g>0){ fx_gain(fx_g-1,v,e==3); return; }
    if(fx_g<3&&v+fx_off[fx_g]-fx_off[fx_g+1]<38.f){ if(++fx_up>=30){ fx_gain(fx_g+1,v,0); return; } } else fx_up=0; }
  if(++fx_cnt<10) return;                                                     /* about 0.1 s */
  static int odd; fx_cnt=0; fx_lv=fx_mx<0.f?0.f:fx_mx; fx_mx=-1e9f; fx_have=1; fx_sig=fx_lv>=(fx_wide?8.f:6.f);
  fx_tr[fx_tn&15]=fx_lv; if(++fx_tn>=1<<20) fx_tn=16;
  if(fx_lv>fx_pk) fx_pk=fx_lv;
  if((odd^=1)){ for(int i=0;i+1<FXN;i++){ if(fx_h[i]!=fx_h[i+1]){ fx_h[i]=fx_h[i+1]; fx_col(i); } } fx_h[FXN-1]=(uint8_t)(fx_lv>80.f?80.f:fx_lv); fx_col(FXN-1); }
  if(e==3&&(fx_gset!=4||!fx_g)) fx_msg("OVERLOAD: VERY CLOSE. USE A SMALLER ANTENNA",WARN);
  if(fx_mt&&!--fx_mt){ fx_msg(fx_tip,DIM); fx_mt=0; }
  fx_show(); }
static void fx_find(uint32_t st){ float p[49], mx=-1e9f, n; int bi=24, e; uint32_t f0=fx_f;
  fx_msg("FINDING THE CENTRE...",TXT);
  for(int i=0;i<49;i++){ int32_t f=(int32_t)f0+(i-24)*(int32_t)st; p[i]=-1e9f; if(f<1000||f>6355000) continue; e=ui_rx_hook((unsigned)f,0,fx_g,1,&p[i],&n); if(e&&e!=3){ p[i]=-1e9f; continue; } if(p[i]>mx){ mx=p[i]; bi=i; } }
  int below=0; for(int i=0;i<49;i++) if(p[i]<mx-8.f) below++;
  if(mx>-1e8f&&below>=30){                               /* stands clear of most of the span: narrow. Centre it between its -6 dB edges */
    int l=bi,r=bi; while(l>0&&p[l-1]>mx-6.f) l--; while(r<48&&p[r+1]>mx-6.f) r++;
    fx_f=(uint32_t)((int32_t)f0+((l+r)-48)*(int32_t)st/2); fx_wide=0; fx_reset(); fx_draw(); fx_msg("CENTRED ON THE SIGNAL",ACC); }
  else { fx_wide=1; fx_reset(); fx_draw(); fx_msg("NO NARROW SIGNAL HERE NOW: USING WIDE",WARN); } }
#ifdef HOST
void ui_sg_dbg(int k,uint32_t*f,int*ex,int*n){ *n=sg_npk; if(k<sg_npk){ *f=sg_pk[k].f; *ex=sg_pk[k].ex; } }
void ui_fx_dbg(uint32_t*f,int*wide,float*lv,int*sig,int*g,float*off){ *f=fx_f; *wide=fx_wide; *lv=fx_lv; *sig=fx_sig; *g=fx_g; for(int i=0;i<4;i++) off[i]=fx_off[i]; }
#endif
