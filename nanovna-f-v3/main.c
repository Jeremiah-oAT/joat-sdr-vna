/* JoAT SDR firmware for the NanoVNA-F V3 - https://j0at.com
   Copyright (C) 2026 JoAT. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE) */
#include "hal.h"
#include "gfx.h"
#include "ui.h"
#include "touch.h"
#include "rf.h"
#include "rx.h"
#include "store.h"
#include "usb.h"
#include "otm8009a_init.h"
static uint16_t panel_id[3], panel_after[3];   /* screen ID before / after set-up (see lcd_start) */
enum { P_B0, P_DEFAULT, P_ALT, P_A0, P_82, P_T2, P_T2B, P_OTM };
static const char*const panel_name[]={"B0","DEFAULT","ALT","A0","82","TYPE2","TYPE2 BRIGHT","OTM8009A"};
#define PF_AUTO 0xFFu
static uint16_t bkp9, bkp10;                     /* stock 0.6.3's screen-type backup registers DR9, DR10 */
static int panel_set, panel_forced, panel_alt;   /* which register set went out (see lcd_start), how it was chosen, saved flag */
#define POLL_MS 5
#define DEBOUNCE 4
#define REPEAT_FIRST 700
#define REPEAT_NEXT 300
#define BG RGB(14,18,24)
#define TXT RGB(235,240,245)
#define ACC RGB(0,230,120)
#define WARN RGB(255,120,40)
/* defaults measured on the Rev.D unit (2026-11-10); Menu > Touch Calibration overrides them until power-off */
static int cal_ok=1, cal_swap=0, cx0=315, cxd=3538, cy0=473, cyd=3186;   /* raw value at pixel 40, raw span for 720 / 400 px */
typedef struct { uint32_t magic; int32_t swap,x0,xd,y0,yd; uint32_t sum; } tcal_t;       /* touch calibration, storage slot 31 */
#define TC_MAGIC 0x4A544348u
static uint32_t tsum(const tcal_t*t){ return t->magic^(uint32_t)t->swap^(uint32_t)t->x0*3u^(uint32_t)t->xd*5u^(uint32_t)t->y0*7u^(uint32_t)t->yd*11u^0xA5A5u; }
static void tcal_load(void){ const tcal_t*t=store_ptr(31); if(t->magic!=TC_MAGIC||t->sum!=tsum(t)) return;
  if((t->xd>300||t->xd<-300)&&(t->yd>300||t->yd<-300)){ cal_swap=t->swap?1:0; cx0=t->x0; cxd=t->xd; cy0=t->y0; cyd=t->yd; } }
static int tcal_save(void){ tcal_t t={TC_MAGIC,cal_swap,cx0,cxd,cy0,cyd,0}; t.sum=tsum(&t); return store_write(31,&t,sizeof t); }
static char* put_i(char*p,int v){ char t[12]; int n=0; unsigned u; if(v<0){*p++='-';u=(unsigned)-v;} else u=(unsigned)v; do{t[n++]=(char)('0'+u%10);u/=10;}while(u); while(n)*p++=t[--n]; return p; }
static char* put_s(char*p,const char*s){ while(*s)*p++=*s++; return p; }
static void cross(int x,int y,uint16_t c){ gfx_fill(x-20,y-1,41,3,c); gfx_fill(x-1,y-20,3,41,c); }
static void status(int rx,int ry){ char t[40]; char*e=put_s(t,"PEN "); e=put_i(e,touch_pen()); e=put_s(e,"  RAW X "); e=put_i(e,rx); e=put_s(e,"  Y "); e=put_i(e,ry); e=put_s(e,"      "); *e=0; gfx_text(150,300,t,2,TXT,BG); }
/* wait for a steady press and return its raw reading; returns 0 if a button was pressed instead */
static int get_point(int*rx,int*ry){
  for(int n=0;;n++){ if(buttons()) { while(buttons()) delay_ms(10); return 0; }
    if(n%40==0){ int a,b; touch_raw_any(&a,&b); status(a,b); }          /* live readout, even if the pen line never fires */
    if(touch_pen()){ delay_ms(60); if(touch_pen()&&touch_raw(rx,ry)){ status(*rx,*ry); while(touch_pen()) delay_ms(10); delay_ms(150); return 1; } }
    delay_ms(5); } }
static void calibrate(void){
  static const int px[3]={40,760,760}, py[3]={40,40,440}; int rx[3],ry[3];
  gfx_fill(0,0,LCD_W,LCD_H,BG);
  gfx_text(150,180,"TOUCH CALIBRATION",4,ACC,BG);
  gfx_text(150,230,"TOUCH EACH CROSS AS IT APPEARS",2,TXT,BG);
  gfx_text(150,256,"USE A FINGERNAIL OR STYLUS. ANY BUTTON = SKIP",2,TXT,BG);
  for(int i=0;i<3;i++){ cross(px[i],py[i],ACC); if(!get_point(&rx[i],&ry[i])) return;   /* skipped: keep the current calibration */
    cross(px[i],py[i],RGB(60,70,80)); }
  int dx=rx[1]-rx[0], dy=ry[1]-ry[0]; int sw=(dx<0?-dx:dx)<(dy<0?-dy:dy);
  if(sw) for(int i=0;i<3;i++){ int t=rx[i]; rx[i]=ry[i]; ry[i]=t; }
  int nx0=rx[0], nxd=rx[1]-rx[0], ny0=ry[1], nyd=ry[2]-ry[1];
  int good=(nxd>300||nxd<-300)&&(nyd>300||nyd<-300);
  int saved=-1; if(good){ cal_swap=sw; cx0=nx0; cxd=nxd; cy0=ny0; cyd=nyd; cal_ok=1; saved=tcal_save(); }
  char t[64]; char*e;
  gfx_fill(0,170,LCD_W,150,BG);
  gfx_text(150,180,good?"CALIBRATION OK":"FAILED - KEPT OLD VALUES",4,good?ACC:WARN,BG);
  e=put_s(t,"SWAP "); e=put_i(e,cal_swap); e=put_s(e,"  X0 "); e=put_i(e,cx0); e=put_s(e,"  XD "); e=put_i(e,cxd); *e=0; gfx_text(150,236,t,3,TXT,BG);
  e=put_s(t,"Y0 "); e=put_i(e,cy0); e=put_s(e,"  YD "); e=put_i(e,cyd); *e=0; gfx_text(150,268,t,3,TXT,BG);
  if(good) gfx_text(150,312,saved?"NOT SAVED - STORAGE ERROR":"SAVED - KEPT AFTER POWER OFF",2,saved?WARN:ACC,BG);
  gfx_text(150,356,"TOUCH THE SCREEN OR PRESS A BUTTON",2,TXT,BG);
  int a,b; get_point(&a,&b); }
static int map_touch(int*x,int*y){ int rx,ry; if(!cal_ok||!touch_raw(&rx,&ry)) return 0;
  if(cal_swap){ int t=rx; rx=ry; ry=t; }
  *x=40+(rx-cx0)*720/cxd; *y=40+(ry-cy0)*400/cyd; return *x>=0&&*x<LCD_W&&*y>=0&&*y<LCD_H; }
static unsigned last_khz; static int last_err;
static unsigned rxm_lo;                                      /* first LO now set for SIGINT / fox hunt, 0 = unknown */
static int rf_off(unsigned khz){ last_khz=0; rxm_lo=0; return rf_carrier(khz); }      /* UI calls this with 0 when a band screen closes */
static int meas(unsigned khz,float*re,float*im){                             /* tune, let the synthesizers settle, take one reading */
  unsigned d=khz>last_khz?khz-last_khz:last_khz-khz; int first=!last_khz||khz<last_khz||d>50000u;   /* long wait only when jumping back to the start or a big step (was: any step over 2 MHz, which slowed every point on wide bands) */
  if(!rf_carrier(khz)) return 9;
  int fast=ui_fast(); last_khz=khz; delay_ms(first?12:fast?1:3);
  int e=rx_ratio_n(re,im,fast); if(e==3) e=0;                                       /* clipping is not fatal */
  last_err=e; return e; }
static int scan_meas(unsigned khz,int side,int gain,float*db){   /* side 0: LO above (f + 44.99 MHz), 1: LO below */
  static unsigned last; unsigned lo=side?khz-44990u:khz+44990u;
  rf_gain(gain); if(!rf_listen(lo)) return 9;
  unsigned d=lo>last?lo-last:last-lo; last=lo; delay_ms(d>20000u?10:3);
  last_khz=0;                                                 /* the VNA screens must re-tune from scratch afterwards */
  return rx_power(db); }
static int rx_meas(unsigned khz,int side,int gain,int mode,float*db,float*noise){
  static int g0=-1; unsigned lo=side?khz-44990u:khz+44990u;
  if(gain!=g0||!rxm_lo){ rf_gain(gain); if(rxm_lo) delay_ms(2); g0=gain; }
  if(lo!=rxm_lo){ unsigned d=lo>rxm_lo?lo-rxm_lo:rxm_lo-lo; int first=!rxm_lo; if(!rf_listen(lo)) return 9; rxm_lo=lo; last_khz=0; delay_ms(first||d>50000u?10:1); }
  if(mode==1) return rx_narrow(db,noise);
  *noise=0; return mode==0?rx_quick(db):rx_power(db); }
/* A run of n scan points, st kHz apart. While one capture runs, the one before it is worked out. A nudged point waits
   0.28 ms (120 samples) before its 0.47 ms look, a recalibrated one 1.05 ms. The first point uses the long settling. */
static int rx_sweep(unsigned khz,unsigned st,int n,uint8_t*out){
  float v,nz; int e=rx_meas(khz,0,3,0,&v,&nz), clip=e==3; if(e&&e!=3) return e;
  int q=(int)(v*2.f+0.5f); out[0]=(uint8_t)(q<0?0:q);
  int ps=0;                                                  /* samples to skip in the capture still to be worked out */
  for(int i=1;i<=n;i++){ int s=0;
    if(i<n){ unsigned lo=khz+(unsigned)i*st+44990u; int r=rf_nudge(lo);
      if(!r){ for(;i<n;i++){ e=rx_meas(khz+(unsigned)i*st,0,3,0,&v,&nz); if(e&&e!=3) return e; clip|=e==3; q=(int)(v*2.f+0.5f); out[i]=(uint8_t)(q<0?0:q); } break; }   /* MAX2870 units: one at a time */
      rxm_lo=lo; s=r==1?120:450; rx_grab(i&1,s+200); }
    if(i>1){ clip|=rx_grab_peak((i-1)&1,ps,200,&v)==3; q=(int)(v*2.f+0.5f); out[i-1]=(uint8_t)(q<0?0:q); }
    if(i<n&&rx_grab_wait()) return 1;
    ps=s; }
  return clip?3:0; }
static int sig(unsigned khz,int tone){ last_khz=0; return rf_signal(khz,tone); }   /* signal generator screen */
static int drv_mode=-1;
static const char* rfdrv(int press){
  if(press){ drv_mode=drv_mode<0?1:drv_mode==1?0:-1; rf_off(0); rf_init(drv_mode); }
  return drv_mode<0?(rf_strap()?"RF DRIVER: AUTO (LMX)":"RF DRIVER: AUTO (MAX)"):drv_mode?"RF DRIVER: FORCE LMX":"RF DRIVER: FORCE MAX"; }
static char* put_h4(char*p,unsigned v){ for(int i=12;i>=0;i-=4){ unsigned d=(v>>i)&15u; *p++=(char)(d<10?'0'+d:'A'+d-10); } return p; }
/* Chip RAM size setting (Artery user system data, read only). EOPB0 0xFE = 224 KB SRAM, 0xFF = 96 KB (factory default).
   Stock 0.6.x needs 224 KB; this firmware uses 64 KB, so it runs either way. FAP 0xA5 = read protection off. */
static uint8_t usd_eopb0(void){ return *(volatile uint8_t*)0x1FFFF810u; }
static uint8_t usd_fap(void){ return *(volatile uint8_t*)0x1FFFF800u; }
static char* put_ram(char*e){ uint8_t v=usd_eopb0();
  e=put_s(e,v==0xFE?"224K":v==0xFF?"96K":"?"); e=put_s(e," (EOPB0 "); e=put_h4(e,v); e=put_s(e,")"); return e; }
static void diag(void){
  char t[64]; char*e;
  gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(20,14,"JOAT SDR - V1.8 DIAGNOSTICS",3,ACC,BG);
  e=put_s(t,"STRAP PC12   PULL-DOWN "); e=put_i(e,rf_strap_pd()); e=put_s(e,"   PULL-UP "); e=put_i(e,rf_strap_pu()); *e=0; gfx_text(20,70,t,3,TXT,BG);
  e=put_s(t,"DRIVER IN USE  "); e=put_s(e,rf_strap()?"LMX2572":"MAX2870"); e=put_s(e,drv_mode<0?"  (AUTO)":"  (FORCED)"); *e=0; gfx_text(20,110,t,3,TXT,BG);
  if(rf_strap()){ unsigned a=rf_lmx_readback(1,44), b=rf_lmx_readback(2,44), c=rf_lmx_readback(1,125);
    e=put_s(t,"LMX READBACK  R44 "); e=put_h4(e,a); *e++=' '; e=put_h4(e,b); e=put_s(e,"  R125 "); e=put_h4(e,c); *e=0; gfx_text(20,150,t,3,TXT,BG); }
  else gfx_text(20,150,"LMX READBACK  (MAX DRIVER ACTIVE)",3,TXT,BG);
  e=put_s(t,"CLOCK GEN A "); e=put_s(e,(rx_ack()&1)?"OK":"NO ACK"); e=put_s(e,"   B "); e=put_s(e,(rx_ack()&2)?"OK":"NO ACK"); e=put_s(e,board_xtal?"   XTAL OK":"   XTAL FAIL"); *e=0; gfx_text(20,230,t,3,TXT,BG);
  e=put_s(t,"LAST RECEIVER STATUS "); e=put_i(e,last_err); e=put_s(e,"  (0 OK, 1 ADC, 2 NO SIGNAL)"); *e=0; gfx_text(20,270,t,2,TXT,BG);
  e=put_s(t,"SCREEN ID"); for(int i=0;i<3;i++){ *e++=' '; e=put_h4(e,panel_id[i]); }
  *e=0; gfx_text(20,310,t,2,TXT,BG); e=put_s(t,"SCREEN SET "); e=put_s(e,panel_name[panel_set]); e=put_s(e,panel_forced?" (FORCED)":" (AUTO)"); *e=0; gfx_text(20,340,t,2,TXT,BG); e=put_s(t,"SAVED CHOICE "); e=put_s(e,panel_alt==(int)PF_AUTO?"AUTO":panel_name[panel_alt]); e=put_s(e,"  BKP "); e=put_h4(e,bkp9); *e++=' '; e=put_h4(e,bkp10); *e=0; gfx_text(20,370,t,2,TXT,BG);
  e=put_s(t,"CHIP RAM "); e=put_ram(e); e=put_s(e,usd_fap()==0xA5?"  READ PROT OFF":"  READ PROT ON"); *e=0; gfx_text(20,400,t,2,TXT,BG);
  ui_qr(640,300,5); gfx_text(652,432,"J0AT.COM",2,ACC,BG);
  gfx_text(20,456,"TOUCH THE SCREEN OR PRESS A BUTTON TO GO BACK",2,WARN,BG);
  while(buttons()||touch_pen()) delay_ms(10);
  for(;;){ unsigned p=rf_pins();
    e=put_s(t,"PINS LIVE   PD3 "); e=put_i(e,p&1); e=put_s(e,"   PD12 "); e=put_i(e,(p>>1)&1); e=put_s(e,"   PB14 "); e=put_i(e,(p>>2)&1); *e=0; gfx_text(20,190,t,3,TXT,BG);
    if(buttons()||touch_pen()) break; delay_ms(100); }
  while(buttons()||touch_pen()) delay_ms(10); delay_ms(150); }
/* ---------- screen variants ----------
   F V3 units ship with several different panels. The stock 0.6.0 firmware reads the screen ID (registers
   0x0400..0x0402) and picks one of six register sets; lcd_start() follows the same rules:
     ID xx 82 xx -> 82 set          ID A0 80 xx -> A0 set          ID B0 80 00 -> B0 set (the one V1.0-V1.6b1 always sent)
     ID 00 40 00 -> OTM8009A        ID 00 80 00 -> ALT set if the unit is flagged, else DEFAULT     any other ID -> DEFAULT
   Stock keeps the 00 80 00 flag as a file lcd.txt = "1" on its USB drive; the factory sets it for the glass that
   needs it; 0.6.3 adds a TYPE2 set and battery-backed registers DR9/DR10. This firmware also keeps a saved choice in
   storage slot 39: hold LEFT while switching on for the next set, RIGHT for the previous one.
   The NT35510-style sets are generated from stock 0.6.0 (lcd_panels.c). The OTM8009A ID check and set-up come from
   pumatrax's community build (github.com/pumatrax/joat-nanovna-f-v3); its register table is from HamRadioDude's
   NanoVNA-DipStick fv3-0.2 (GPL v3). */
extern const uint16_t lcd_nt_default[], lcd_nt_alt[], lcd_nt_a0[], lcd_nt_82[], lcd_nt_b0[], lcd_nt_t2[], lcd_nt_t2b[];
static void lcd_otm_init(void){
  unsigned n=sizeof otm_init/sizeof otm_init[0]-2;
  for(unsigned i=0;i<n;){
    uint16_t reg=otm_init[i++], count=otm_init[i++];
    if(reg==0xFFFF){ delay_ms(otm_init[i]); i+=count; continue; }
    lcd_cmd(reg);
    for(unsigned k=0;k<count;k++) lcd_dat(otm_init[i++]);
    if(reg==0xBD01){ lcd_cmd(0xBD02); lcd_dat(0x28); }
    if(reg==0x1100) delay_ms(120);
  } }
#define PF_MAGIC 0x4C434432u                     /* "LCD2": saved screen choice, slot 39 */
typedef struct { uint32_t magic, choice, sum; } pflag_t;
static unsigned pflag_load(void){ const pflag_t*f=store_ptr(39);
  if(f&&f->magic==PF_MAGIC&&f->sum==(f->magic^f->choice^0x5A5A5A5Au)&&(f->choice<=P_OTM)) return f->choice;
  return PF_AUTO; }
static void pflag_save(unsigned c){ pflag_t f={PF_MAGIC,c,0}; f.sum=f.magic^f.choice^0x5A5A5A5Au; store_write(39,&f,sizeof f); }
/* LEFT at power-on steps forward, RIGHT back: AUTO, ALT, TYPE2, TYPE2 BRIGHT, DEFAULT, A0, 82, B0, OTM8009A */
static const uint8_t pf_tab[]={PF_AUTO,P_ALT,P_T2,P_T2B,P_DEFAULT,P_A0,P_82,P_B0,P_OTM};
static unsigned pf_step(unsigned c,int d){ unsigned n=sizeof pf_tab, i=0;
  while(i<n&&pf_tab[i]!=c) i++; if(i==n) i=0;
  return pf_tab[(i+n+(unsigned)d)%n]; }
static int panel_pick(const uint16_t*id){          /* stock 0.6.3's rules (routine at 0x0802d564) */
  if(id[1]==0x82) return P_82;
  if(id[1]==0x80){
    if(id[0]==0xA0) return P_A0;
    if(id[0]==0xB0) return id[2]==0?P_B0:P_DEFAULT;
    if(id[0]==0&&id[2]==0){ unsigned t=(bkp9==0x25)?bkp10:0;   /* stock: backup DR9 = 0x25 -> DR10 is the type, else lcd.txt */
      return t==1?P_ALT:t==2?P_T2:P_DEFAULT; } }
  if(id[0]==0&&id[1]==0x40&&id[2]==0) return P_OTM;
  return P_DEFAULT; }
static void bkp_read(void){
  *(volatile uint32_t*)0x4002101Cu|=(1u<<28)|(1u<<27);          /* CRM APB1EN: PWR + BKP clocks */
  for(volatile int i=0;i<100;i++){}
  bkp9=*(volatile uint16_t*)(0x40006C00u+4*9); bkp10=*(volatile uint16_t*)(0x40006C00u+4*10); }
/* Write the choice where stock 0.6.3 also looks (battery-backed DR9 = 0x25, DR10 = type) so it survives a firmware
   update (which can wipe storage slot 39) and stock 0.6.3 picks the same set. Only the three 00 80 00 types exist there. */
static void bkp_write(unsigned c){
  int t=c==P_DEFAULT?0:c==P_ALT?1:c==P_T2?2:-1;
  *(volatile uint32_t*)0x40007000u|=(1u<<8);                    /* PWR: allow backup-domain writes */
  if(t<0){ *(volatile uint16_t*)(0x40006C00u+4*9)=0; }          /* other choices: clear the stock flag */
  else { *(volatile uint16_t*)(0x40006C00u+4*10)=(uint16_t)t; *(volatile uint16_t*)(0x40006C00u+4*9)=0x25; }
  *(volatile uint32_t*)0x40007000u&=~(1u<<8);
  bkp_read(); }
static void lcd_start(void){
  board_lcd_id(panel_id);
  bkp_read();
  uint32_t b=buttons();
  unsigned c=pflag_load();
  /* OK at power-on belongs to the bootloader (update mode), so: LEFT = next set, RIGHT = previous set */
  if(b&1u){ c=pf_step(c,1); pflag_save(c); bkp_write(c); }
  else if(b&4u){ c=pf_step(c,-1); pflag_save(c); bkp_write(c); }
  panel_alt=(int)c;
  if(c!=PF_AUTO){ panel_set=(int)c; panel_forced=1; }
  else panel_set=panel_pick(panel_id);
  switch(panel_set){
    case P_OTM: lcd_otm_init(); break;
    case P_DEFAULT: gfx_lcd_send(lcd_nt_default); break;
    case P_ALT: gfx_lcd_send(lcd_nt_alt); break;
    case P_T2: gfx_lcd_send(lcd_nt_t2); break;
    case P_T2B: gfx_lcd_send(lcd_nt_t2b); break;
    case P_A0: gfx_lcd_send(lcd_nt_a0); break;
    case P_82: gfx_lcd_send(lcd_nt_82); break;
    default: gfx_lcd_send(lcd_nt_b0); }
  if(b&5u){                                       /* show the choice big enough to read on a split screen */
    char t[40],*p=put_s(t,"SCREEN SET: "); p=put_s(p,c==PF_AUTO?"AUTO":panel_name[c]); *p=0;
    gfx_fill(0,0,LCD_W,LCD_H,BG); gfx_text(20,150,t,5,ACC,BG); gfx_text(20,260,"LEFT AT POWER-ON: NEXT   RIGHT: PREVIOUS",3,TXT,BG);
    delay_ms(2500); }
  board_lcd_id(panel_after);
  if(b) while(buttons()) delay_ms(10); }            /* a button held through power-on is not a press on the home screen */

/* ---------- USB: screen mirror and remote control for viewer/joatview.py ---------- */
static int mir_resync;
static void mir_sink(const uint8_t*b,int n){               /* wait for room; if the host stops reading, drop out and redraw once it catches up */
  uint32_t t0=board_ms();
  while(!usb_write(b,n)){ if(!usb_ready()||board_ms()-t0>250u){ gfx_mirror=0; mir_resync=usb_ready(); return; } } }
static void mir_start(void){ gfx_mirror=mir_sink; gfx_mirror_header(); ui_redraw(); }
static void usb_task(void){
  static uint8_t cmd[5]; static int cn;
  if(gfx_mirror&&!usb_ready()){ gfx_mirror=0; mir_resync=0; }
  if(mir_resync&&usb_ready()&&usb_tx_empty()){ mir_resync=0; mir_start(); }
  int c;
  while((c=usb_getc())>=0){
    if(!cn&&c!='S'&&c!='X'&&c!='t'&&c!='b'&&c!='V'&&c!='I') continue;       /* ignore line endings and stray bytes */
    cmd[cn++]=(uint8_t)c;
    int need=cmd[0]=='t'?5:cmd[0]=='b'?2:1; if(cn<need) continue; cn=0;
    if(cmd[0]=='S'){ if(usb_ready()) mir_start(); }                 /* start mirroring: header, then the whole screen */
    else if(cmd[0]=='X'){ gfx_mirror=0; mir_resync=0; }             /* stop */
    else if(cmd[0]=='t'){ int x=cmd[1]|cmd[2]<<8, y=cmd[3]|cmd[4]<<8; if(x<LCD_W&&y<LCD_H) ui_event(EV_TOUCH,x,y); }   /* tap */
    else if(cmd[0]=='b'){ if(cmd[1]>=1&&cmd[1]<=3) ui_event(cmd[1]==1?EV_LEFT:cmd[1]==2?EV_OK:EV_RIGHT,0,0); }        /* button */
    else if(cmd[0]=='V'&&!gfx_mirror){ static const char v[]="JOAT SDR NANOVNA-F V3 V1.8\r\n"; usb_write((const uint8_t*)v,(int)sizeof v-1); }
    else if(cmd[0]=='I'&&!gfx_mirror){ char t[160],*p=t; p=put_s(p,"LCD PRE");                 /* panel ID, as in pumatrax's build */
      for(int i=0;i<3;i++){ *p++=' '; p=put_h4(p,panel_id[i]); }
      p=put_s(p," POST"); for(int i=0;i<3;i++){ *p++=' '; p=put_h4(p,panel_after[i]); }
      p=put_s(p," SET "); p=put_s(p,panel_name[panel_set]); if(panel_forced) p=put_s(p," FORCED"); p=put_s(p," RAM "); p=put_ram(p); p=put_s(p," SAVED "); p=put_s(p,panel_alt==(int)PF_AUTO?"AUTO":panel_name[panel_alt]); p=put_s(p," BKP"); *p++=' '; p=put_h4(p,bkp9); *p++=' '; p=put_h4(p,bkp10);
      *p++='\r'; *p++='\n'; usb_write((const uint8_t*)t,(int)(p-t)); } } }
int main(void){
  board_init(); touch_init(); lcd_start(); rf_init(-1); rx_init(); usb_init();
  tcal_load(); ui_store_write=store_write; ui_store_ptr=store_ptr; ui_bl_hook=board_backlight; ui_batt_hook=board_batt_mv; ui_touch_cal_hook=calibrate; ui_rf_hook=rf_off; ui_meas_hook=meas; ui_diag_hook=diag; ui_scan_hook=scan_meas; ui_sig_hook=sig; ui_rx_hook=rx_meas; ui_rx_sweep_hook=rx_sweep; ui_ms_hook=board_ms; ui_start();
  uint32_t stable=buttons(), cand=stable, cnt=0, held=0; int pen=0, pcnt=0, in_band=0;
  for(;;){
    usb_task();
    if(ui_band_active()){                    /* live sweep: one point per pass, inputs checked between points */
      ui_sweep_step();
      uint32_t b=buttons(); int x,y; static uint32_t pb; static int hold;
      if(!in_band){ in_band=1; pb=b; hold=0; }                     /* a button still held from the previous screen is not a new press */
      if(b&&b!=pb){ hold=0; ui_event((b&2)?EV_OK:(b&1)?EV_LEFT:EV_RIGHT,0,0); }
      else if(b&&(b==1||b==4)&&++hold>=20){ hold=15; ui_event(b==1?EV_LEFT:EV_RIGHT,0,0); }     /* hold left/right to repeat */
      pb=b; if(b) continue;
      else if(touch_pen()){ delay_ms(30); if(touch_pen()&&map_touch(&x,&y)){ while(touch_pen()) delay_ms(10); ui_event(EV_TOUCH,x,y); } }
      stable=buttons(); cand=stable; cnt=0; held=0; pen=0; pcnt=0;
      continue; }
    in_band=0;
    { static uint32_t idle; if(++idle>=3000u){ idle=0; ui_batt_refresh(); } }      /* about every 15 s on the home screen */
    uint32_t raw=buttons();
    if(raw!=cand){ cand=raw; cnt=0; } else if(cnt<DEBOUNCE) cnt++;
    if(cnt==DEBOUNCE && cand!=stable){
      uint32_t press=cand&~stable; stable=cand; held=0;
      if(press&2) ui_event(EV_OK,0,0); else if(press&1) ui_event(EV_LEFT,0,0); else if(press&4) ui_event(EV_RIGHT,0,0); }
    if(stable==1||stable==4){ held+=POLL_MS; if(held>=REPEAT_FIRST){ held-=REPEAT_NEXT; ui_event(stable==1?EV_LEFT:EV_RIGHT,0,0); } } else held=0;
    /* touch: one event per press, taken once the press has been steady for 30 ms */
    if(touch_pen()){ if(!pen && ++pcnt>=6){ int x,y; pen=1; if(map_touch(&x,&y)) ui_event(EV_TOUCH,x,y); } }
    else { pcnt=0; pen=0; }
    delay_ms(POLL_MS); } }
