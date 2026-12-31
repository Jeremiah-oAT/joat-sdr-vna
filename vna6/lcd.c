/* JoAT VNA6 LCD diagnostic, GPL-3.0-or-later.
 * Slow 8080-style GPIO bus; no FMC, RF, SPI flash, or backlight accesses.
 * Measured PD4 /RD, PD5 /WR, PD11 candidate RS, PD13 candidate /RESET.
 * Data D0-D4 and D15 continuity confirmed; D5-D14 inferred from FMC.
 * J4 position 24 is ground; CS and position 25 not confirmed. v0.3.23:
 * PD3 loads like the LCD lines, PD7 does not.
 * v0.3.24: roles swapped as a trial. PD13 (J4 L29) = /CS, open-drain low.
 * PD3 (J4 L25) = /RESET, weak pulls only, never an output.
 * No LCD GPIO activity until an explicit LCD command.
 */
#include "lcd.h"
#include "usb.h"
#define R(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define B(n) (1u<<(n))
#define RCC_AHB4ENR R(0x580244e0u)
#define GD 0x58020c00u
#define GE 0x58021000u
#define MODER 0u
#define OTYPER 4u
#define SPEED 8u
#define PUPDR 12u
#define IDR 16u
#define ODR 20u
#define BSRR 24u
#define RD B(4)
#define WR B(5)
#define RS B(11)
#define RESET B(3)
#define CANDIDATE_CS B(13)
#define CTRL (RD|WR|RS)
static unsigned state, encoding, pixels;
static unsigned scan_mode,scan_pass,bias_active,bias_result,bias_level,old_cs_mode,old_cs_pull;
static uint32_t deadline;
static char reply[490];
static unsigned initialized, reset_low, reset_high, ctrl_fault, data_fault, words, reads;
static void clear_check(void) {
    reset_low=reset_high=2u; /* 2 = not sampled */
    ctrl_fault=data_fault=words=reads=0;
}
static void check_ctrl(unsigned expected,unsigned mask) {
    ctrl_fault|=(R(GD+IDR)^expected)&mask;
}

static void barrier(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static void settle(void) {
    barrier();
    for(unsigned i=0;i<160u;i++) __asm__ volatile("nop");
    barrier();
}
static void pairs(uint32_t port,unsigned off,unsigned mask,unsigned value) {
    uint32_t bits=0,set=0;
    for(unsigned i=0;i<16u;i++) if(mask&B(i)) { bits|=3u<<(2*i); set|=value<<(2*i); }
    R(port+off)=(R(port+off)&~bits)|set;
}
static void set(uint32_t port,unsigned mask,unsigned value) {
    R(port+BSRR)=(value&mask)|((mask&~value)<<16);
}
/* Assert PD13 as chip select: open-drain low. Restored after each scan pass. */
static void cs_bias_begin(void) {
    bias_result=0;bias_level=2;
    old_cs_mode=(R(GD+MODER)>>26)&3u;
    old_cs_pull=(R(GD+PUPDR)>>26)&3u;
    R(GD+OTYPER)|=CANDIDATE_CS;
    set(GD,CANDIDATE_CS,0);
    pairs(GD,PUPDR,CANDIDATE_CS,0);
    pairs(GD,MODER,CANDIDATE_CS,1);
    settle();bias_active=1;bias_result=1;
    bias_level=(R(GD+IDR)&CANDIDATE_CS)?1u:0u;
}
static void cs_bias_end(void) {
    if(!bias_active)return;
    set(GD,CANDIDATE_CS,CANDIDATE_CS);
    pairs(GD,MODER,CANDIDATE_CS,old_cs_mode);
    pairs(GD,PUPDR,CANDIDATE_CS,old_cs_pull);
    barrier();bias_active=0;
}
static void data_mode(unsigned mode) {
    pairs(GD,MODER,LCD_DM,mode);
    pairs(GE,MODER,LCD_EM,mode);
    barrier();
}
static void data_pull(unsigned pull) {
    pairs(GD,PUPDR,LCD_DM,pull);pairs(GE,PUPDR,LCD_EM,pull);
    settle();
}
static uint16_t snapshot(void) {return (uint16_t)lcd_decode(R(GD+IDR),R(GE+IDR));}
static void prepare(void) {
    RCC_AHB4ENR|=B(3)|B(4); (void)RCC_AHB4ENR; barrier();
    data_mode(0); /* Inputs before touching strobe signals. */
    data_pull(0);
    /* Preset /RD and /WR high before switching to outputs. */
    set(GD,CTRL|RESET,CTRL|RESET);
    R(GD+OTYPER)&=~(LCD_DM|CTRL);
    R(GE+OTYPER)&=~LCD_EM;
    R(GD+OTYPER)|=RESET;
    pairs(GD,SPEED,LCD_DM|CTRL|RESET,0);
    pairs(GE,SPEED,LCD_EM,0);
    pairs(GD,PUPDR,CTRL,0);
    pairs(GD,MODER,CTRL,1);
    pairs(GD,PUPDR,RESET,1); /* weak high; PD3 is never an output */
    pairs(GD,MODER,RESET,0);
    settle();initialized=1;
}
static void idle_pull_test(void) {
    data_mode(0);
    data_pull(1);diag.lcd_up_idle=snapshot();
    data_pull(2);diag.lcd_down_idle=snapshot();
    data_pull(0);
}
/* Check the actual MCU pad samples during every active transfer. The check
 * cannot establish signal arrival at the panel. Never drive unknown pins.
 * Leave data in input mode on a mismatch; no new writes after a fault. */
static void check_data_pads(void) {
    /* Idle strobes throughout; no actual LCD data writes. */
    if(ctrl_fault)return;
    set(GD,CTRL,CTRL);settle();check_ctrl(CTRL,CTRL);
    if(ctrl_fault)return;
    for(unsigned i=0;i<32u;i++){
        unsigned v=i<16u?1u<<i:(0xffffu^(1u<<(i-16u)));
        set(GD,LCD_DM,lcd_d_encode(v));set(GE,LCD_EM,lcd_e_encode(v));
        data_mode(1);settle();
        data_fault|=snapshot()^v;
        data_mode(0);
        if(data_fault)break;
        tick();
    }
}
static void write_word(uint16_t v,unsigned is_data) {
    if(ctrl_fault||data_fault)return;
    unsigned idle=RD|WR|(is_data?RS:0u);
    set(GD,CTRL,idle);settle();
    check_ctrl(idle,CTRL);
    if(ctrl_fault)return;
    set(GD,LCD_DM,lcd_d_encode(v));set(GE,LCD_EM,lcd_e_encode(v));
    data_mode(1);settle();
    data_fault|=snapshot()^v;
    if(!data_fault){
        set(GD,WR,0);settle();check_ctrl(idle&~WR,CTRL);
        data_fault|=snapshot()^v;
        set(GD,WR,WR);settle();check_ctrl(idle,CTRL);
        data_fault|=snapshot()^v;
        ++words;
    }
    data_mode(0);
    set(GD,CTRL,CTRL);settle();check_ctrl(CTRL,CTRL);
}
static void command(uint16_t reg) {write_word(reg,0);}
static void write_data(uint16_t v) {write_word(v,1);}
static void dcs(unsigned reg) {
    command((uint16_t)(encoding==16 ? reg<<8 : reg));
}
static void test_window(unsigned reg) {
    const unsigned params[]={0,0,0,LCD_TEST_SIDE-1u};
    if(encoding==8) dcs(reg);
    for(unsigned i=0;i<4;i++){
        if(encoding==16) command((uint16_t)((reg<<8)|i));
        write_data((uint16_t)params[i]);
    }
}
static uint16_t read_cycle(void) {
    if(ctrl_fault||data_fault)return 0;
    set(GD,RD,0);settle();check_ctrl(WR|RS,CTRL);
    uint16_t v=snapshot();
    set(GD,RD,RD);settle();check_ctrl(CTRL,CTRL);++reads;
    return v;
}
static void probe(unsigned pull,volatile uint32_t *v) {
    static const uint16_t regs[]={0x0400,0x0401,0x0402,0xda00,0xdb00,0xdc00};
    unsigned j=0;
    for(unsigned i=0;i<sizeof regs/sizeof regs[0];i++){
        command(regs[i]);
        data_pull(pull);
        v[j++]=read_cycle();
    }
    /* Standard DCS 8-bit command encodings: capture dummy and next 3 words. */
    command(0x0004);data_pull(pull);
    for(unsigned i=0;i<4;i++) v[j++]=read_cycle();
    command(0x00d3);data_pull(pull);
    for(unsigned i=0;i<4;i++) v[j++]=read_cycle();
    data_pull(0);
    set(GD,CTRL,CTRL);
}
static char *str(char *p,const char *s) {while(*s)*p++=*s++;return p;}
static char *hex4(char *p,unsigned v) {
    const char *d="0123456789ABCDEF";
    for(int i=12;i>=0;i-=4)*p++=d[(v>>i)&15u];
    return p;
}
static char *field(char *p,unsigned v) {*p++=' ';return hex4(p,v);}
static char *rows(char *p,const char *title,volatile uint32_t *v) {
    p=str(p,title);p=str(p," 0400/1/2:");
    for(unsigned i=0;i<3;i++)p=field(p,v[i]);
    p=str(p," DA/DB/DC:");
    for(unsigned i=3;i<6;i++)p=field(p,v[i]);
    p=str(p," DCS04:");
    for(unsigned i=6;i<10;i++)p=field(p,v[i]);
    p=str(p," DCS D3:");
    for(unsigned i=10;i<14;i++)p=field(p,v[i]);
    return str(p,"\r\n");
}
static char *bus_reply(char *p) {
    p=str(p,"BUS idle UP/DOWN:");p=field(p,diag.lcd_up_idle);p=field(p,diag.lcd_down_idle);
    p=str(p," PD3:");*p++=(R(GD+IDR)&RESET)?'1':'0';
    return str(p,"\r\n");
}
static char *hex8(char *p,uint32_t v) {
    p=hex4(p,v>>16);return hex4(p,v);
}
static char *status_reply(char *p) {
    p=str(p,"PADS RESET low/high: ");*p++='0'+reset_low;*p++=' ';*p++='0'+reset_high;
    p=str(p," (2=not sampled)\r\nCTRL ERR PD mask:");p=field(p,ctrl_fault);
    p=str(p," DATA ERR D mask:");p=field(p,data_fault);
    p=str(p,"\r\nWR/RD cycles (hex):");p=field(p,words);p=field(p,reads);
    p=str(p,"\r\nRCC AHB4ENR: ");p=hex8(p,RCC_AHB4ENR);
    p=str(p,"\r\nPD MODER/IDR/ODR: ");p=hex8(p,R(GD+MODER));*p++=' ';
    p=hex8(p,R(GD+IDR));*p++=' ';p=hex8(p,R(GD+ODR));
    p=str(p,"\r\nPE MODER/IDR/ODR: ");p=hex8(p,R(GE+MODER));*p++=' ';
    p=hex8(p,R(GE+IDR));*p++=' ';p=hex8(p,R(GE+ODR));
    return str(p,"\r\n");
}
const char *lcd_status(void) {
    if(state)return "LCD BUSY\r\n";
    if(!initialized)return "LCD: run LCD:CHECK? first\r\n";
    *status_reply(reply)=0;return reply;
}
static int abort_fault(void) {
    if(!(ctrl_fault||data_fault))return 0;
    data_mode(0);data_pull(0);
    pairs(GD,MODER,CTRL,0);pairs(GD,PUPDR,CTRL,1);
    set(GD,CTRL,CTRL);
    cs_bias_end();scan_mode=0;
    usb_send_text("LCD ERROR: MCU pin readback mismatch; stopped active cycles\r\n");
    state=0;diag.lcd_state=0xe3u;
    return 1;
}
const char *lcd_bus(void) {
    if(state) return "LCD BUSY\r\n";
    if(!initialized)clear_check();
    prepare();idle_pull_test();
    *bus_reply(reply)=0;
    return reply;
}
const char *lcd_request(void) {
    if(state) return "LCD BUSY\r\n";
    scan_mode=0;encoding=0;state=1;diag.lcd_state=1;
    return "LCD:ID scheduled; waiting for panel reset\r\n";
}
const char *lcd_test(unsigned format) {
    if(state) return "LCD BUSY\r\n";
    if(format!=8 && format!=16) return "LCD ERROR: invalid encoding\r\n";
    scan_mode=0;encoding=format;state=1;diag.lcd_state=1;
    return format==16 ? "LCD:TEST16 scheduled; look for color stripes\r\n"
                      : "LCD:TEST8 scheduled; look for color stripes\r\n";
}
const char *lcd_scan(void) {
    if(state)return "LCD BUSY\r\n";
    scan_mode=1;scan_pass=0;encoding=16;state=1;diag.lcd_state=1;
    return "LCD:SCAN scheduled; two wake/read trials (CS=PD13 low, RESET=PD3)\r\n";
}
/* Per-command pull-up/down comparison after sleep-out + display-on.
 * Same read cycles under both pulls, including dummy/extra words.
 * Stable bits suggest a responding device; not proof of its identity. */
static void scan_read(void) {
    static const uint16_t regs16[]={0x0400,0x0401,0x0402,0xda00,0xdb00,0xdc00,0x0900,0x0a00,0x0c00,0xd300};
    static const uint16_t regs8[]={0x0004,0x00da,0x00db,0x00dc,0x0009,0x000a,0x000c,0x00d3};
    const uint16_t *regs=encoding==16?regs16:regs8;
    unsigned n=encoding==16?sizeof regs16/sizeof regs16[0]:sizeof regs8/sizeof regs8[0];
    unsigned stable=0,first_reg=0,first_word=0,first_up=0,first_down=0;
    for(unsigned i=0;i<n;i++){
        uint16_t up[4],down[4];
        command(regs[i]);data_pull(1);
        for(unsigned j=0;j<4;j++)up[j]=read_cycle();
        command(regs[i]);data_pull(2);
        for(unsigned j=0;j<4;j++)down[j]=read_cycle();
        data_pull(0);
        if(abort_fault())return;
        for(unsigned j=0;j<4;j++){
            unsigned driven=~(up[j]^down[j])&0xffffu;
            if(driven&&!stable){
                first_reg=regs[i];first_word=j;
                first_up=up[j];first_down=down[j];
            }
            stable|=driven;
        }
        tick();
    }
    char *p=reply;
    p=str(p,encoding==16?"SCAN 16-bit ":"SCAN 8-bit ");
    p=str(p,"CS=PD13 RST=PD3");
    if(bias_result==1){p=str(p," level=");*p++='0'+bias_level;}
    p=str(p," STABLE mask:");p=field(p,stable);
    if(stable){
        p=str(p,"\r\nFIRST reg/word/up/down:");p=field(p,first_reg);p=field(p,first_word);
        p=field(p,first_up);p=field(p,first_down);
    }
    p=str(p," ERR CTRL/DATA:");p=field(p,ctrl_fault);p=field(p,data_fault);*p++='\r';*p++='\n';*p=0;
    usb_send_text(reply);
    cs_bias_end();++diag.lcd_count;
    if(stable){
        usb_send_text("SCAN: possible panel drive; stopped for review\r\n");
        scan_mode=0;state=0;diag.lcd_state=11;return;
    }
    if(++scan_pass>=2u){
        usb_send_text("SCAN complete: no stable response in any trial\r\n");
        scan_mode=0;state=0;diag.lcd_state=11;return;
    }
    encoding=(scan_pass&1u)?8u:16u;
    state=1;diag.lcd_state=1;
}
void lcd_poll(void) {
    if(!state) return;
    if(state==1){
        clear_check();prepare();
        cs_bias_begin();
        idle_pull_test();
        check_ctrl(CTRL,CTRL);
        if(abort_fault())return;
        /* Weak pull-down holds /RESET low; nothing else holds this line. */
        pairs(GD,PUPDR,RESET,2);
        deadline=diag.heartbeat+20u;state=2;diag.lcd_state=2;
        return;
    }
    if((diag.heartbeat-deadline)&0x80000000u)return;
    if(state==2){
        reset_low=(R(GD+IDR)&RESET)?1u:0u;
        pairs(GD,PUPDR,RESET,1);
        deadline=diag.heartbeat+150u;state=3;diag.lcd_state=3;
        return;
    }
    if(state==9){
        dcs(0x29); /* display on */
        if(abort_fault())return;
        deadline=diag.heartbeat+30u;state=10;diag.lcd_state=10;return;
    }
    if(state==10){scan_read();return;}
    if(state==5){
        dcs(0x3a);write_data(0x55); /* RGB565 */
        dcs(0x29); /* display on */
        if(abort_fault())return;
        deadline=diag.heartbeat+20u;state=6;diag.lcd_state=6;return;
    }
    if(state==6){
        test_window(0x2a);test_window(0x2b);dcs(0x2c);
        if(abort_fault())return;
        pixels=0;state=7;diag.lcd_state=7;return;
    }
    if(state==7){
        /* Keep USB responsive between short batches. */
        for(unsigned n=0;n<16u && pixels<LCD_TEST_SIDE*LCD_TEST_SIDE;n++){
            write_data(lcd_test_color(pixels++));
            if(abort_fault())return;
            tick();
        }
        if(pixels==LCD_TEST_SIDE*LCD_TEST_SIDE){
            usb_send_text(encoding==16 ?
                "LCD TEST16 commands sent; inspect panel for color stripes\r\n" :
                "LCD TEST8 commands sent; inspect panel for color stripes\r\n");
            ++diag.lcd_count;state=0;diag.lcd_state=8;
        }
        return;
    }
    reset_high=(R(GD+IDR)&RESET)?1u:0u;
    if(reset_low!=0u || reset_high!=1u){
        usb_send_text("LCD ERROR: PD3 reset did not read low then high; no active data writes attempted\r\n");
        cs_bias_end();scan_mode=0;state=0;diag.lcd_state=0xe1u;return;
    }
    idle_pull_test();
    if((diag.lcd_up_idle!=0xffffu)||(diag.lcd_down_idle!=0u)){
        char *p=bus_reply(reply);
        p=str(p,"LCD ERROR: data bus did not follow weak pulls; no active bus writes attempted\r\n");
        *p=0;usb_send_text(reply);
        cs_bias_end();scan_mode=0;state=0;diag.lcd_state=0xe2u;return;
    }
    check_data_pads();
    if(abort_fault())return;
    if(scan_mode){
        dcs(0x11); /* wake before reads; standard documented command */
        if(abort_fault())return;
        deadline=diag.heartbeat+150u;state=9;diag.lcd_state=9;return;
    }
    if(encoding){
        dcs(0x11); /* Sleep out; no vendor-specific power/gamma registers. */
        if(abort_fault())return;
        deadline=diag.heartbeat+150u;state=5;diag.lcd_state=5;return;
    }
    probe(1,diag.lcd_up);
    if(abort_fault())return;
    probe(2,diag.lcd_down);
    if(abort_fault())return;
    char *p=bus_reply(reply);
    p=rows(p,"LCD UP",diag.lcd_up);
    p=rows(p,"LCD DOWN",diag.lcd_down);
    *p=0;
    usb_send_text(reply);
    ++diag.lcd_count;state=0;diag.lcd_state=4;
}
