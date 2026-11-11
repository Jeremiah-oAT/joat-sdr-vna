/* Receiver bring-up for NanoVNA-F V3 Rev.D.
   Chain (from stock fw 0.6.0): RF x LO1 (LMX #2 at f + 44.99 MHz) -> ~45 MHz filter -> x LO2 (MS5351 "A", CLK0 = 44.84 MHz)
   -> 150 kHz -> op-amp -> PA6 = ADC1 channel 6, sampled continuously with DMA.
   Clock generators: two MS5351M, both at I2C address 0x60 on separate bit-banged buses: A = PB0 SCL / PB1 SDA, B = PB8 SCL / PB9 SDA.
   Here: ADC clock 6 MHz, 1.5-cycle sampling -> 14 clocks per sample -> 428,571.43 samples/s, so 150 kHz = 7/20 cycle per sample
   and a 2000-sample block holds exactly 700 cycles. */
#include "rx.h"
#include "hal.h"
#define R32(a) (*(volatile uint32_t*)(a))
#define CRM   0x40021000u
#define GPIOA 0x40010800u
#define GPIOB 0x40010C00u
#define GPIOC 0x40011000u
#define ADC1  0x40012400u
#define DMA1  0x40020000u
#define SET(p,m) (R32((p)+0x10)=(m))
#define CLR(p,m) (R32((p)+0x14)=(m))
static void pin_mode(uint32_t port,int pin,uint32_t nib){ volatile uint32_t*r=(volatile uint32_t*)(port+(pin<8?0:4)); int sh=(pin&7)*4; *r=(*r&~(0xFu<<sh))|(nib<<sh); }
/* ---------- bit-banged I2C ---------- */
static uint32_t scl,sda;
static void idel(void){ for(volatile int i=0;i<40;i++){} }
static void i_start(void){ SET(GPIOB,sda); SET(GPIOB,scl); idel(); CLR(GPIOB,sda); idel(); CLR(GPIOB,scl); idel(); }
static void i_stop(void){ CLR(GPIOB,sda); idel(); SET(GPIOB,scl); idel(); SET(GPIOB,sda); idel(); }
static int i_byte(uint8_t v){            /* returns 1 if the chip acknowledged */
  for(int i=0;i<8;i++){ if(v&0x80) SET(GPIOB,sda); else CLR(GPIOB,sda); idel(); SET(GPIOB,scl); idel(); CLR(GPIOB,scl); idel(); v<<=1; }
  SET(GPIOB,sda); idel(); SET(GPIOB,scl); idel(); int ack=!(R32(GPIOB+0x08)&sda); CLR(GPIOB,scl); idel(); return ack; }
static int i_write(int bus,const uint8_t*d,int n){     /* d[0] = first register, then data (auto-increment) */
  scl=bus?(1u<<8):(1u<<0); sda=bus?(1u<<9):(1u<<1);
  i_start(); int ok=i_byte(0x60<<1); for(int i=0;i<n;i++) ok&=i_byte(d[i]); i_stop(); return ok; }
static const uint8_t cg_init[]={            /* stock table at 0x080334d4: length, register, data... */
  2,3,0xFF, 4,16,0x80,0x80,0x80, 2,183,0xC0, 9,26,0,1,0,0x0E,0,0,0,0, 9,34,0,1,0,0x0E,0,0,0,0, 2,177,0xA0,
  9,58,0,1,0,0x32,0,0,0,0, 2,18,0x6C, 2,3,0x00, 0 };
/* chip A CLK0 = 768 MHz / (17 + 143/1121) = 44.840000 MHz, from PLLA, 2 mA drive (what stock's 0x0802eca0(44840000) produces) */
static const uint8_t cg_lo2[]={ 9,42,0x04,0x61,0x00,0x06,0x90,0x00,0x01,0x70, 2,16,0x0C, 2,177,0xA0, 0 };
static int cg_table(int bus,const uint8_t*t){ int ok=1; while(*t){ ok&=i_write(bus,t+1,*t); t+=1+*t; } return ok; }
/* ---------- sampling + DSP ---------- */
/* One reading = one 4300-sample capture (10 ms): reference, reflection, reference again.
   Every block is 1000 samples = exactly 350 cycles of 150 kHz, and every block starts on a multiple of 20 samples
   (one full repeat of the 7/20-cycle-per-sample phase). The reflection block sits exactly midway between the two
   reference blocks, so the reference "as it was during the reflection block" is the first one turned through half
   the angle between them - this removes the slow creep between the MCU crystal and the 24 MHz TCXO. */
#define NCAP 4300
#define NBLK 1000
#define A0 100          /* reference   : samples  100..1099 (switch state 1) */
#define SW 1100         /* -> state 2, 1.4 ms to settle */
#define B0 1700         /* reflection  : samples 1700..2699 (state 2) */
#define SW2 2700        /* -> state 1 */
#define A1 3300         /* reference   : samples 3300..4299 */
static uint16_t cap[NCAP];
static int ack_a, ack_b;
static const float c20[20]={ 1.f,0.95105652f,0.80901699f,0.58778525f,0.30901699f,0.f,-0.30901699f,-0.58778525f,-0.80901699f,-0.95105652f,
  -1.f,-0.95105652f,-0.80901699f,-0.58778525f,-0.30901699f,0.f,0.30901699f,0.58778525f,0.80901699f,0.95105652f };
static int corr(const uint16_t*x,float*re,float*im){        /* x points at a block start; returns 1 if the block touches the ADC rails */
  float sr=0.f,si=0.f; int ic=0, clip=0;
  for(int n=0;n<NBLK;n++){ unsigned u=x[n]; if(u<12u||u>4083u) clip=1; float v=(float)u; sr+=v*c20[ic]; si-=v*c20[ic>=5?ic-5:ic+15]; ic+=7; if(ic>=20) ic-=20; }
  *re=sr; *im=si; return clip; }
int rx_ack(void){ return (ack_a?1:0)|(ack_b?2:0); }
/* Low-band source (below 23.5 MHz): clock generator B, CLK1, from its PLLB (24 MHz x 32 = 768 MHz), as stock 0x0802ee18 does:
   fractional divider a + b/c = 768 MHz / (f x R), with the output R divider /8 at or below 4 MHz and /64 at or below 500 kHz.
   Working in kHz makes b/c exact (c = f x R in kHz is far below the chip's 2^20 limit). */
static int low_on;
void rx_lowsrc(unsigned khz){                 /* 0 = off */
  uint8_t m[10];
  if(!khz){ if(low_on){ m[0]=3; m[1]=0xFE; i_write(1,m,2); m[0]=17; m[1]=0x80; i_write(1,m,2); low_on=0; } return; }
  unsigned rd=khz<=500u?6u:khz<=4000u?3u:0u, fo=khz<<rd, a=768000u/fo, b=768000u%fo, c=b?fo:1u;
  uint32_t q=(128u*b)/c, p1=128u*a+q-512u, p2=128u*b-c*q, p3=c;
  m[0]=50; m[1]=(uint8_t)(p3>>8); m[2]=(uint8_t)p3; m[3]=(uint8_t)((rd<<4)|((p1>>16)&3u)); m[4]=(uint8_t)(p1>>8); m[5]=(uint8_t)p1;
  m[6]=(uint8_t)(((p3>>12)&0xF0u)|((p2>>16)&0xFu)); m[7]=(uint8_t)(p2>>8); m[8]=(uint8_t)p2; i_write(1,m,9);
  m[0]=17; m[1]=(uint8_t)(0x2Cu|(b?0u:0x40u)); i_write(1,m,2);           /* CLK1: on, from PLLB, 2 mA (stock), integer mode when exact */
  if(!low_on){ m[0]=177; m[1]=0xAC; i_write(1,m,2); m[0]=3; m[1]=0xFC; i_write(1,m,2); low_on=1; delay_ms(3); } }
void rx_init(void){
  R32(CRM+0x18)|=(1u<<2)|(1u<<3)|(1u<<4)|(1u<<9); R32(CRM+0x14)|=1u;       /* GPIOA/B/C, ADC1; DMA1 */
  SET(GPIOB,(1u<<0)|(1u<<1)|(1u<<8)|(1u<<9)); pin_mode(GPIOB,0,0x6u); pin_mode(GPIOB,1,0x6u); pin_mode(GPIOB,8,0x6u); pin_mode(GPIOB,9,0x6u);  /* open drain */
  delay_ms(5);
  ack_b=cg_table(1,cg_init); ack_a=cg_table(0,cg_init); ack_a&=cg_table(0,cg_lo2);
  pin_mode(GPIOA,6,0x0u);                                                   /* PA6 analog */
  R32(ADC1+0x08)=1u; delay_ms(2);
  R32(ADC1+0x08)|=(1u<<3); for(uint32_t t=100000;t&&(R32(ADC1+0x08)&(1u<<3));t--){}
  R32(ADC1+0x08)|=(1u<<2); for(uint32_t t=1000000;t&&(R32(ADC1+0x08)&(1u<<2));t--){}
  R32(ADC1+0x04)=0; R32(ADC1+0x10)&=~(7u<<18); R32(ADC1+0x2C)=0; R32(ADC1+0x34)=6u;   /* one channel: 6, 1.5-cycle sampling */
  R32(DMA1+0x08)=0; R32(DMA1+0x10)=ADC1+0x4Cu; R32(DMA1+0x14)=(uint32_t)cap;
  R32(ADC1+0x08)=1u|(1u<<1)|(1u<<8)|(7u<<17)|(1u<<20);                      /* on, continuous, DMA, software trigger */
  R32(ADC1+0x08)|=(1u<<22);                                                 /* start */
}
static void sw_state(int st){            /* stock sweep 0x0802f5b4: state 1 = PC3 high, state 2 = PC3 low; PC4, PC5, PA1, PA5 low in both */
  CLR(GPIOC,(1u<<4)|(1u<<5)); CLR(GPIOA,(1u<<1)|(1u<<5)); if(st==1) SET(GPIOC,1u<<3); else CLR(GPIOC,1u<<3); }
int rx_ratio(float*re,float*im){             /* reflection / reference. 0 ok, 1 sampling timed out, 2 no reference signal, 3 ADC clipped */
  sw_state(1);
  R32(DMA1+0x08)=0; R32(DMA1+0x04)=0xFu; R32(DMA1+0x0C)=NCAP; R32(DMA1+0x08)=0x0580u|1u;   /* 16-bit, memory increment, one shot */
  uint32_t t=3000000; int stage=0, err=0;
  for(;;){ uint32_t left=R32(DMA1+0x0C);
    if(stage==0&&left<=NCAP-SW){ sw_state(2); stage=1; } else if(stage==1&&left<=NCAP-SW2){ sw_state(1); stage=2; }
    if(left==0) break; if(!--t){ err=1; break; } }
  R32(DMA1+0x08)=0; sw_state(1);
  if(err) return 1;
  float ar,ai,br,bi,cr,ci; int clip=corr(cap+A0,&ar,&ai)|corr(cap+B0,&br,&bi)|corr(cap+A1,&cr,&ci);
  float m1=ar*ar+ai*ai, m2=cr*cr+ci*ci;
  if(m1<2.5e5f||m2<2.5e5f) return 2;                               /* under 1 ADC count of 150 kHz: the source or an LO is not running */
  float zr=cr*ar+ci*ai, zi=ci*ar-cr*ai, zn=__builtin_sqrtf(zr*zr+zi*zi), hr=1.f+zr/zn, hi=zi/zn, hn=__builtin_sqrtf(hr*hr+hi*hi);
  if(hn>1e-3f){ hr/=hn; hi/=hn; float g=0.5f*(1.f+__builtin_sqrtf(m2/m1)), tr=(ar*hr-ai*hi)*g, ti=(ar*hi+ai*hr)*g; ar=tr; ai=ti; }
  float ma=ar*ar+ai*ai;
  *re=(br*ar+bi*ai)/ma; *im=(bi*ar-br*ai)/ma; return clip?3:0; }
