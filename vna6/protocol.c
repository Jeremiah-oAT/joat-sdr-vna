/* JoAT VNA6 USB CDC protocol: adapted from JoAT SDR NanoVNA-F V3 usb.c
 * Copyright (C) 2026 JoAT. GPL-3.0-or-later. See LICENSE.
 * USB VID/PID 1209:0001 is a pid.codes test identifier, for bench use only.
 */
#include "protocol.h"
#include "lcd.h"
#include "fmc.h"
#include "screen.h"
#include "usb.h"
#include "dfu.h"
#include "synth.h"
#include "vna.h"
#include "rfsw.h"
static const uint8_t device[18] = {
    18,1,0x00,0x02,0x02,0x00,0x00,64,0x09,0x12,0x01,0x00,0x03,0x03,1,2,3,1
};
/* CDC ACM: control 0, data 1, bulk EP1 both directions, notification EP2 IN. */
static const uint8_t config[67]={
    9,2,67,0,2,1,0,0xC0,50,
    9,4,0,0,1,0x02,0x02,0x01,0,
    5,0x24,0x00,0x10,0x01,
    5,0x24,0x01,0x00,0x01,
    4,0x24,0x02,0x02,
    5,0x24,0x06,0x00,0x01,
    7,5,0x82,0x03,8,0,32,
    9,4,1,0,2,0x0A,0x00,0x00,0,
    7,5,0x01,0x02,64,0,0,
    7,5,0x81,0x02,64,0,0
};
static const uint8_t lang[]={4,3,9,4};
static const uint8_t vendor[]={10,3,'J',0,'o',0,'A',0,'T',0};
static const uint8_t product[]={42,3,'J',0,'o',0,'A',0,'T',0,' ',0,'V',0,'N',0,'A',0,'6',0,' ',0,'D',0,'i',0,'a',0,'g',0,'n',0,'o',0,'s',0,'t',0,'i',0,'c',0};
static const uint8_t serial[]={20,3,'V',0,'N',0,'A',0,'6',0,'D',0,'I',0,'A',0,'G',0,'6',0};
static const uint8_t zero[]={0,0}, one[]={1,0};
static Plan send(const uint8_t *p,unsigned n,unsigned wanted) {
    return (Plan){SEND,p,n<wanted?n:wanted,0};
}
static Plan act(enum Action a,unsigned v){ return (Plan){a,0,0,v}; }
static int ep_ok(uint16_t i) { return i==0 || i==0x80 || i==1 || i==0x81 || i==0x82; }
Plan usb_request(Setup s,unsigned configured,const uint8_t line[7]) {
    if(s.type==0x80 && s.request==6) {
        unsigned d=s.value>>8, i=s.value&255;
        if(d==1 && i==0) return send(device,sizeof device,s.length);
        if(d==2 && i==0) return send(config,sizeof config,s.length);
        if(d==3) switch(i) {
            case 0:return send(lang,sizeof lang,s.length);
            case 1:return send(vendor,sizeof vendor,s.length);
            case 2:return send(product,sizeof product,s.length);
            case 3:return send(serial,sizeof serial,s.length);
        }
    }
    if(s.type==0 && s.request==5 && s.value<128 && !s.index && !s.length) return act(ADDRESS,s.value);
    if(s.type==0 && s.request==9 && s.value<=1 && !s.index && !s.length) return act(CONFIG,s.value);
    if(s.type==0x80 && s.request==8 && s.length==1) return send(configured?one:zero,1,s.length);
    if(s.request==0 && s.length==2) {
        if(s.type==0x80 && s.index==0) return send(one,2,s.length);
        if(s.type==0x81 && s.index<=1) return send(zero,2,s.length);
        if(s.type==0x82 && ep_ok(s.index)) return send(zero,2,s.length);
    }
    if(s.type==0x81 && s.request==10 && s.index<=1 && s.length==1) return send(zero,1,s.length);
    if(s.type==1 && s.request==11 && s.index<=1 && !s.value && !s.length) return act(ACK,0);
    if(s.type==2 && (s.request==1 || s.request==3) && s.value==0 && !s.length && s.index && s.index!=0x80 && ep_ok(s.index))
        return act(s.request==1?CLEAR_HALT:SET_HALT,s.index);
    if(s.index==0 && configured) {
        if(s.type==0x21 && s.request==0x20 && s.length==7) return act(LINE_OUT,0);
        if(s.type==0xA1 && s.request==0x21 && s.length==7) return send(line,7,s.length);
        if(s.type==0x21 && s.request==0x22 && s.length==0) return act(CONTROL,s.value);
        if(s.type==0x21 && s.request==0x23 && s.length==0) return act(ACK,0);
    }
    return act(STALL,0);
}
static int eq(const char *a,const char *b){
    while(*a && *a==*b) { ++a;++b; }
    return *a==*b;
}
/* Typed text is echoed. Backspace works; arrow keys and spaces at either end
 * are ignored. An unknown command is shown back so a slip is easy to see. */
const char *command_byte(Command *c,uint8_t b) {
    static uint8_t esc;                      /* inside an arrow-key sequence */
    if(b==27) { esc=1; return 0; }
    if(esc) {
        if(esc==1 && (b=='[' || b=='O')) { esc=2; return 0; }
        if(esc==2 && b<64) return 0;
        if(esc==2 && b<=126) { esc=0; return 0; }
        esc=0;
    }
    if(b==8 || b==127) {
        if(c->used && !c->overflow) { --c->used; usb_send_text("\b \b"); }
        return 0;
    }
    if(b=='\r' || b=='\n') {
        if(c->used || c->overflow) usb_send_text("\r\n");
        while(c->used && c->buf[c->used-1]==' ') --c->used;
        if(c->overflow) { c->overflow=0;c->used=0;return "ERR: command too long\r\n"; }
        if(!c->used) return 0;
        c->buf[c->used]=0; c->used=0;
        if(c->buf[0]=='V' && c->buf[1]=='N' && c->buf[2]=='A' && vna_command(c->buf+3)) return 0;
        if((c->buf[0]=='S' && c->buf[1]=='I' && c->buf[2]=='G') || (c->buf[0]=='F' && c->buf[1]=='O' && c->buf[2]=='X')) { if(vna_sigint_command(c->buf)) return 0; }
        if(c->buf[0]=='S' && c->buf[1]=='W') {
            if(synth_rf_on() && (synth_sweeping() || synth_busy()>=4)) synth_rf_stop("stopped by command");
            if(rfsw_command(c->buf+2)) return 0;
        }
        /* While the test signal is on, any other command switches it off. */
        if(synth_rf_on()) { synth_rf_stop("stopped by command"); if(eq(c->buf,"RF:OFF")) return 0; }
        if(eq(c->buf,"RF:OFF")) return "RF is already off\r\n";
        {   /* RF:U9A, RF:9A, U9A, and SWEEP: in front of the same names */
            const char *t=c->buf;
            unsigned sweep=0;
            if(t[0]=='R' && t[1]=='F' && t[2]==':') t+=3;
            else if(t[0]=='S' && t[1]=='W' && t[2]=='E' && t[3]=='E' && t[4]=='P' && t[5]==':') { t+=6; sweep=1; }
            if(*t=='U') ++t;
            if(t!=c->buf && (*t=='4' || *t=='9')) {
                int which=*t=='9'?9:4;
                unsigned o=!t[1]?3u:eq(t+1,"A")?1u:eq(t+1,"B")?2u:0u;
                if(o) { if(sweep) synth_sweep(which,o); else synth_rf(which,o); return 0; }
            }
        }
        if(eq(c->buf,"LCD:PINS")) { screen_pins_page(1); return "Pin finder. LCD:HOME goes back\r\n"; }
        if(eq(c->buf,"RX:SCAN")) { synth_rx(0); return 0; }
        if(eq(c->buf,"RX:MAP")) { synth_rx(1); return 0; }
        if(eq(c->buf,"*IDN?")) return "JOAT,VNA6,DIAG,0.4.1\r\n";
        if(eq(c->buf,"PING")||eq(c->buf,"PING?")) return "PONG\r\n";
        if(eq(c->buf,"VER?")) return "0.4.1\r\n";
        if(eq(c->buf,"HELP?")) return "*IDN? PING? VER? HELP? LCD:BUS? LCD:ID? LCD:TEST16 LCD:TEST8 LCD:CHECK? LCD:STATUS? LCD:SCAN? LCD:FMC? LCD:CAP LCD:HOME LCD:ROT TOUCH:CAL PIN:LIST LCD:BARS LCD:BARS0 LCD:FMCDUMP LCD:FAULT? DFU SYN:CHECK SYN:REF SYN:OFF RF:U4 RF:U9 RF:U4A RF:U4B RF:U9A RF:U9B RF:OFF VNA VNA:800:1000 VNA:FULL VNA:CAL VNA:VIEW VNA:RAW VNA:DATA VNA:S2P VNA:TIME VNA:SETTLE SIG SIG:DIAG SIG:TEST SIG:OFF FOX:146.565 RX:SCAN RX:MAP SWEEP:U4 SWEEP:U9 SW? SW:C1..SW:C32 SW:TEST SW:28 SW:35 SW:37 SW:38 SW:39 SW:0 SW:1 SW:OFF U7:TEST U11:TEST CLK:OFF I2C:SCAN U7:DUMP U11:DUMP\r\n";
        /* GPIO-based LCD diagnostics (from v0.3.3) */
        if(eq(c->buf,"LCD:BUS?")) return lcd_bus();
        if(eq(c->buf,"LCD:ID?")||eq(c->buf,"LCD:CHECK?")) return lcd_request();
        if(eq(c->buf,"LCD:SCAN?")) return lcd_scan();
        if(eq(c->buf,"LCD:STATUS?")) return lcd_status();
        if(eq(c->buf,"LCD:TEST16")) return lcd_test(16);
        if(eq(c->buf,"LCD:TEST8")) return lcd_test(8);
        /* FMC-based LCD driver (new in v0.3.4) */
        if(eq(c->buf,"LCD:FMC?")) { fmc_init_and_probe(); return 0; }
        if(eq(c->buf,"LCD:CAP")) { cap_start(); return 0; }
        if(eq(c->buf,"LCD:BARS")) { lcd_bars(1); return 0; }
        if(eq(c->buf,"LCD:HOME")) { screen_home(); return "OK\r\n"; }
        if(eq(c->buf,"LCD:ROT")) { screen_rotate(); return 0; }
        if(eq(c->buf,"TOUCH:CAL")) { screen_touch_cal(); return "OK\r\n"; }
        if(eq(c->buf,"PIN:LIST")) { screen_pins(); return 0; }
        if(eq(c->buf,"LCD:BARS0")) { lcd_bars(0); return 0; }
        if(eq(c->buf,"LCD:FMCDUMP")) { fmc_dump_regs(); return 0; }
        if(eq(c->buf,"LCD:FAULT?")) { fmc_fault_dump(); return 0; }
        /* I2C bus scan: find GPIO expander (U21) or other I2C devices */
        if(eq(c->buf,"I2C:SCAN")) { i2c_scan_all(); return 0; }
        if(eq(c->buf,"SYN:CHECK")) { synth_check(); return 0; }
        if(eq(c->buf,"SYN:REF")) { synth_ref(); return 0; }
        if(eq(c->buf,"SYN:OFF")) { synth_off(); return 0; }
        if(eq(c->buf,"DFU")) { dfu_request(1); return "OK restarting into the STM32 USB loader\r\n"; }
        if(eq(c->buf,"UPDATE")) { dfu_request(0); return "OK restarting with a USB drive for updates\r\n"; }
        if(eq(c->buf,"CLK:TEST")||eq(c->buf,"U11:TEST")) { screen_clock(1, 11); return 0; }
        if(eq(c->buf,"U7:TEST")) { screen_clock(1, 7); return 0; }
        if(eq(c->buf,"CLK:OFF")) { screen_clock(0, 11); screen_clock(0, 7); return 0; }
        if(eq(c->buf,"I2C:DUMP")||eq(c->buf,"U11:DUMP")) { i2c_dump_60(11); return 0; }
        if(eq(c->buf,"U7:DUMP")) { i2c_dump_60(7); return 0; }
        usb_send_text("ERR: unknown command: ");
        usb_send_text(c->buf);
        return "\r\n";
    }
    if(b>='a' && b<='z') b=(uint8_t)(b-'a'+'A');
    if(b>=32 && b<=126) {
        if(b==' ' && !c->used) return 0;
        if(c->used+1<sizeof c->buf && !c->overflow) {
            char e[2]={(char)b,0};
            c->buf[c->used++]=(char)b;
            usb_send_text(e);
        }
        else c->overflow=1;
    }
    return 0;
}
