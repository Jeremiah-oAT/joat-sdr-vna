/* JoAT VNA6, STM32H743VIT6 native USB2 OTG FS polling driver.
 * GPL-3.0-or-later. Register definitions checked against ST RM0433 and CMSIS.
 * No DMA, interrupts, host mode, external memory, watchdog, or RF accesses.
 */
#include "usb.h"
#include "protocol.h"
#ifdef UPDATER
#include "updater/msc.h"      /* a USB drive instead of the serial port */
static uint8_t tx[64];
static int txn;               /* waiting packet: length + 1, 0 = none */
#endif
#define R(a) (*(volatile uint32_t *)(uintptr_t)(a))
#define B(n) (1u<<(n))
#define RCC 0x58024400u
#define GPIOA 0x58020000u
#define PWR 0x58024800u
#define CRS 0x40008400u
#define USB 0x40080000u
#define G(o) R(USB+(o))
#define DCFG G(0x800)
#define DCTL G(0x804)
#define DSTS G(0x808)
#define DIEPMSK G(0x810)
#define DOEPMSK G(0x814)
#define DAINTMSK G(0x81c)
#define IN(e,o) G(0x900u+0x20u*(e)+(o))
#define OUT(e,o) G(0xb00u+0x20u*(e)+(o))
#define FIFO(e) G(0x1000u+0x1000u*(e))
#define AHBIDL B(31)
#define RESET B(0)
#define RXFLVL B(4)
#define USBRST B(12)
#define ENUMDNE B(13)
#define XFRC B(0)
#define STUP B(3)
#define EPENA B(31)
#define EPDIS B(30)
#define SETD0 B(28)
#define SNAK B(27)
#define CNAK B(26)
#define STALLBIT B(21)
#define ACTIVE B(15)
#define PKT1 B(19)
#define STUP3 (3u<<29)
#define EPCTL 0
#define EPINT 8
#define EPTSIZ 0x10
#define TXFSTS 0x18

static uint8_t line[7], line_tmp[7];
static uint8_t setup_bytes[8];
static unsigned setup_valid, line_valid, configured, ctrl_phase, pending_addr;
static const uint8_t *ctrl_data;
static unsigned ctrl_left, ctrl_zlp, bulk_busy, halt_in, halt_out, halt_notification;
static Command command;
static uint8_t queue[2048];
static unsigned qhead,qtail;
enum { IDLE, DATA_IN, STATUS_IN, STATUS_OUT, LINE_DATA };

static int wait_reg(volatile uint32_t *p,uint32_t mask,uint32_t value) {
    for (unsigned n=0;n<3000000u;++n) {
        if((*p&mask)==value) return 1;
        if(!(n&255)) tick();
    }
    return 0;
}
static int flush(unsigned tx,unsigned rx) {
    if (tx) {
        G(0x10)=B(5)|(tx<<6);
        if(!wait_reg(&G(0x10),B(5),0)) return 0;
    }
    if(rx) {
        G(0x10)=B(4);
        if(!wait_reg(&G(0x10),B(4),0)) return 0;
    }
    return 1;
}
static void set_error(unsigned n) {
    diag.error=n;
    /* Only touch controller if clock was already verified enabled. */
    if(diag.stage>=3) DCTL|=B(1);
}
void usb_init(void) {
    R(RCC+0x00)|=B(12);  /* HSI48 ON, CPU stays at reset HSI clock. */
    if(!wait_reg(&R(RCC+0x00),B(13),B(13))) {set_error(1);return;}
    R(RCC+0x54)=(R(RCC+0x54)&~(3u<<20))|(3u<<20); /* USBSEL HSI48 */
    diag.rcc_cr=R(RCC);diag.usb_clock=R(RCC+0x54);
    diag.stage=2;
    /* LQFP100 board: do not change regulator or voltage-scale settings.
       Enable only VDD33USB detector; abort if rail is not ready. */
    R(PWR+0x0c)|=B(24);
    if(!wait_reg(&R(PWR+0x0c),B(26),B(26))) {
        diag.pwr=R(PWR+0x0c);set_error(2);return;
    }
    diag.pwr=R(PWR+0x0c);
    R(RCC+0xe0)|=1u;                    /* GPIOA clock */
    (void)R(RCC+0xe0);
    /* PA11 and PA12 only. Leave PA9/PA10, SWD, and all other pins alone. */
    R(GPIOA+0x24)=(R(GPIOA+0x24)&~((15u<<12)|(15u<<16)))|((10u<<12)|(10u<<16));
    R(GPIOA+0x04)&=~(B(11)|B(12));
    R(GPIOA+0x08)|=(3u<<22)|(3u<<24);
    R(GPIOA+0x0c)&=~((3u<<22)|(3u<<24));
    R(GPIOA+0x00)=(R(GPIOA+0x00)&~((3u<<22)|(3u<<24)))|((2u<<22)|(2u<<24));
    R(RCC+0xd8)|=B(27);
    (void)R(RCC+0xd8);
    R(RCC+0x80)|=B(27); (void)R(RCC+0x80);
    R(RCC+0x80)&=~B(27); (void)R(RCC+0x80);
    diag.stage=3;
    G(0x08)=0; /* slave FIFO, no global IRQ and no DMA */
    G(0x0c)|=B(6); /* internal FS PHY */
    if(!wait_reg(&G(0x10),AHBIDL,AHBIDL)) {set_error(3);return;}
    G(0x10)|=RESET;
    if(!wait_reg(&G(0x10),RESET,0)) {set_error(4);return;}
    G(0x0c)=(G(0x0c)&~(B(29)|B(9)|B(8)|(15u<<10)))|B(30)|B(6)|(6u<<10);
    delay_ms(60);
    if(G(0x14)&1u) {set_error(5);return;} /* must be device mode */
    DCTL|=B(1);                 /* soft disconnect during setup */
    G(0x38)=(G(0x38)|B(16))&~B(21);  /* power FS PHY, disable HW VBUS sense */
    G(0x00)|=B(6)|B(7);        /* valid B session override (bench cable only) */
    G(0xe00)=0;                /* ungate USB PHY clock */
    DCFG=(DCFG&~(3u|0x7f0u))|3u; /* FS internal PHY, address zero */
    for(unsigned e=0;e<3;e++){
        IN(e,EPCTL)=0; OUT(e,EPCTL)=0;
        IN(e,EPTSIZ)=0; OUT(e,EPTSIZ)=0;
        IN(e,EPINT)=0xfb7fu; OUT(e,EPINT)=0xfb7fu;
    }
    /* FIFO in 32-bit words: RX 128, EP0 Tx 32, EP1 Tx 64, EP2 Tx 16. */
    G(0x24)=128;
    G(0x28)=(32u<<16)|128u;
    G(0x104)=(64u<<16)|160u;
    G(0x108)=(16u<<16)|224u;
    for(unsigned i=2;i<15;i++) G(0x104+4*i)=0;
    if(!flush(16,1)) {set_error(6);return;}
    DIEPMSK=XFRC; DOEPMSK=XFRC|STUP;
    DAINTMSK=0x00010001u;
    G(0x14)=0xbfffffffu; /* W1C pending flags */
    G(0x18)=RXFLVL|USBRST|ENUMDNE|B(18)|B(19)|B(11)|B(31);
    /* Clock recovery on USB2's 1 kHz SOF, factory HSI48 trim beforehand. */
    R(RCC+0xec)|=B(1); (void)R(RCC+0xec);
    R(CRS+0x04)=(3u<<28)|(34u<<16)|47999u;
    R(CRS+0x00)|=B(5)|B(6);
    diag.core_id=G(0x40);
    line[0]=0;line[1]=0xc2;line[2]=1;line[3]=0;line[4]=0;line[5]=0;line[6]=8;
    pending_addr=256;
    diag.stage=4;
    delay_ms(30);
    DCTL&=~B(1);
    diag.stage=5;
}
static void setup_arm(void) {
    /* Setup packets are accepted by slave-mode core independently of EPENA.
       Avoid reprogramming transfer size while an OUT transfer is active. */
    if(!(OUT(0,EPCTL)&EPENA)) OUT(0,EPTSIZ)=STUP3|PKT1|24u;
}
static void out_arm(unsigned ep) {
    if(ep && (OUT(ep,EPCTL)&EPENA)) return;
    OUT(ep,EPTSIZ)=(ep==0?STUP3:0)|PKT1|64u;
    OUT(ep,EPCTL)|=CNAK|EPENA;
}
static int in_packet(unsigned ep,const uint8_t *p,unsigned len) {
    if(len>64 || (IN(ep,EPCTL)&EPENA)) return 0;
    if((IN(ep,TXFSTS)&0xffffu)<((len+3)/4)) return 0;
    IN(ep,EPINT)=XFRC;
    IN(ep,EPTSIZ)=PKT1|len;
    IN(ep,EPCTL)|=CNAK|EPENA;
    for(unsigned i=0;i<len;i+=4) {
        uint32_t w=0;
        for(unsigned j=0;j<4 && i+j<len;j++) w|=(uint32_t)p[i+j]<<(8*j);
        FIFO(ep)=w;
    }
    return 1;
}
static void stall0(void) {
    ++diag.stalls;
    IN(0,EPCTL)|=STALLBIT;
    OUT(0,EPCTL)|=STALLBIT;
    ctrl_phase=IDLE; ctrl_left=ctrl_zlp=0;
    setup_arm();
}
static int ep0_next(void) {
    unsigned n=ctrl_left>64?64:ctrl_left;
    if(!in_packet(0,ctrl_data,n)) return 0;
    if(n) ctrl_data+=n;
    ctrl_left-=n;
    if(!n) ctrl_zlp=0;
    return 1;
}
static void status_in(void) {
    ctrl_phase=STATUS_IN;
    if(!in_packet(0,0,0)) stall0();
}
#ifdef UPDATER
/* Take back a packet the computer never collected, so that the drive carries on
 * after a reset. Order from RM0433, "IN endpoint disable". */
static void drive_reset(void) {
    if(IN(1,EPCTL)&EPENA) {
        IN(1,EPCTL)|=SNAK;
        (void)wait_reg(&IN(1,EPINT),B(6),B(6));
        IN(1,EPCTL)|=EPDIS|SNAK;
        (void)wait_reg(&IN(1,EPINT),B(1),B(1));
        IN(1,EPINT)=B(1)|XFRC;
        (void)flush(1,0);
    }
    txn=0;bulk_busy=0;msc_reset();
}
#endif
static void set_config(unsigned value) {
    configured=value;
    diag.config=value;
    halt_in=halt_out=halt_notification=0;
    bulk_busy=0;qhead=qtail=0;command.used=command.overflow=0;
#ifdef UPDATER
    drive_reset();
#endif
    if(value) {
        IN(1,EPCTL)=64u|(2u<<18)|(1u<<22)|ACTIVE|SETD0|SNAK;
        OUT(1,EPCTL)=64u|(2u<<18)|ACTIVE|SETD0|SNAK;
        IN(2,EPCTL)=8u|(3u<<18)|(2u<<22)|ACTIVE|SETD0|SNAK;
        DAINTMSK=0x00030007u;
        out_arm(1);diag.stage=8;
    } else {
        for(unsigned e=1;e<3;e++){
            uint32_t v=IN(e,EPCTL); IN(e,EPCTL)=(v&EPENA?EPDIS:0)|SNAK;
            v=OUT(e,EPCTL); OUT(e,EPCTL)=(v&EPENA?EPDIS:0)|SNAK;
        }
        DAINTMSK=0x00010001u;
        diag.stage=7;
    }
}
static void bus_reset(void) {
    ++diag.resets;diag.stage=6;
    configured=bulk_busy=setup_valid=line_valid=ctrl_left=ctrl_zlp=0;
    halt_in=halt_out=halt_notification=0;
    ctrl_phase=IDLE;pending_addr=256;diag.config=diag.control=0;
    command.used=command.overflow=qhead=qtail=0;
    DCFG&=~0x7f0u;
    DCTL&=~B(0);
    if(!flush(16,0)) {set_error(7);return;}
    for(unsigned e=0;e<3;e++){
        IN(e,EPINT)=0xfb7fu;OUT(e,EPINT)=0xfb7fu;
        IN(e,EPCTL)&=~STALLBIT;
        OUT(e,EPCTL)=(OUT(e,EPCTL)&~STALLBIT)|SNAK;
    }
    DAINTMSK=0x00010001u;
    DIEPMSK=XFRC;DOEPMSK=XFRC|STUP;
    setup_arm();
}
static uint16_t le16(const uint8_t *p){return (uint16_t)(p[0]|((uint16_t)p[1]<<8));}
static void ep_halt(unsigned addr,int halt) {
    unsigned ep=addr&15;
    if(addr&128) {
        uint32_t v=IN(ep,EPCTL);
        if(halt) IN(ep,EPCTL)=v|STALLBIT;
        else IN(ep,EPCTL)=(v&~STALLBIT)|SETD0;
        if(ep==1) halt_in=(unsigned)halt; else halt_notification=(unsigned)halt;
    } else {
        uint32_t v=OUT(ep,EPCTL);
        if(halt) OUT(ep,EPCTL)=v|STALLBIT;
        else OUT(ep,EPCTL)=(v&~STALLBIT)|SETD0;
        halt_out=(unsigned)halt;
        if(!halt) out_arm(ep);
    }
}
static void handle_setup(void) {
    if(!setup_valid) return;
    setup_valid=0;line_valid=0;pending_addr=256;ctrl_left=ctrl_zlp=0;
    ctrl_phase=IDLE;
    ++diag.setups;
    Setup s={setup_bytes[0],setup_bytes[1],le16(setup_bytes+2),le16(setup_bytes+4),le16(setup_bytes+6)};
    diag.setup0=(uint32_t)s.type|((uint32_t)s.request<<8)|((uint32_t)s.value<<16);
    diag.setup1=(uint32_t)s.index|((uint32_t)s.length<<16);
    IN(0,EPCTL)&=~STALLBIT; OUT(0,EPCTL)&=~STALLBIT;
    Plan p=usb_request(s,configured,line);
    diag.last_action=(unsigned)p.action;
    /* Endpoint GET_STATUS uses actual halt state. */
    static uint8_t halt_status[2];
    if(p.action==SEND && s.type==0x82 && s.request==0) {
        halt_status[0]=s.index==1?halt_out:(s.index==0x81?halt_in:(s.index==0x82?halt_notification:0));
        p.data=halt_status;
    }
    switch(p.action) {
        case SEND:
            ctrl_data=p.data;ctrl_left=p.len;
            ctrl_zlp=(p.len<s.length && p.len!=0 && !(p.len&63));
            ctrl_phase=DATA_IN;
            if(!ep0_next()) stall0();
            break;
        case ACK:
#ifdef UPDATER
            if(s.type==0x21) drive_reset();
#endif
            status_in();break;
        case ADDRESS:
            /* The H743 OTG (DWC) core needs DAD programmed before the
               zero-length status IN; the core handles when it takes effect
               on the USB bus. Do NOT defer this register write to XFRC.
               See ST USBD_SetAddress and USB_SetDevAddress. */
            DCFG=(DCFG&~0x7f0u)|(p.value<<4);
            ++diag.addr_writes;
            pending_addr=p.value; /* marker only; used to count status ACK */
            status_in();
            break;
        case CONFIG: set_config(p.value);status_in();break;
        case CONTROL: diag.control=p.value;status_in();break;
        case LINE_OUT: ctrl_phase=LINE_DATA;out_arm(0);break;
        case CLEAR_HALT: ep_halt(p.value,0);status_in();break;
        case SET_HALT: ep_halt(p.value,1);status_in();break;
        default: stall0();break;
    }
}
static void in0_done(void) {
    ++diag.ctrl_in_complete;
    if(ctrl_phase==DATA_IN) {
        if(ctrl_left || ctrl_zlp) {if(!ep0_next()) stall0();}
        else {ctrl_phase=STATUS_OUT;out_arm(0);}
    } else if(ctrl_phase==STATUS_IN) {
        if(pending_addr<128) {
            ++diag.addr_acks;
            pending_addr=256;
        }
        ctrl_phase=IDLE;setup_arm();
    }
}
static void out0_done(void) {
    ++diag.ctrl_out_complete;
    if(ctrl_phase==LINE_DATA) {
        if(!line_valid) {stall0();return;}
        for(unsigned i=0;i<7;i++) line[i]=line_tmp[i];
        line_valid=0;status_in();
    } else if(ctrl_phase==STATUS_OUT) {
        ctrl_phase=IDLE;setup_arm();
    } else if(ctrl_phase==IDLE) setup_arm();
}
#ifdef UPDATER
void usb_detach(void) { DCTL|=B(1); }
void usb_send_text(const char *s) { (void)s; }
int usb_idle(void) { return 1; }
#else
int usb_idle(void) { return qhead==qtail && !bulk_busy; }
void usb_send_text(const char *s) {
    unsigned n=0;while(s[n]) ++n;
    unsigned free=(qtail-qhead-1u)&2047u;
    if(n>free) return;
    for(unsigned i=0;i<n;i++) {queue[qhead]=(uint8_t)s[i];qhead=(qhead+1)&2047u;}
}
#endif
static void rx_poll(void) {
    for(unsigned guard=0;guard<32 && (G(0x14)&RXFLVL);++guard) {
        uint32_t status=G(0x20);
        diag.rx_status=status;
        unsigned ep=status&15, n=(status>>4)&0x7ff, kind=(status>>17)&15;
        if(kind!=2 && kind!=6) continue; /* only these statuses contain FIFO payload */
        uint8_t packet[64];
        for(unsigned i=0;i<n;i+=4){
            uint32_t w=FIFO(0);
            for(unsigned j=0;j<4 && i+j<n && i+j<sizeof packet;j++) packet[i+j]=(uint8_t)(w>>(j*8));
        }
        if(kind==6 && ep==0 && n==8) {
            for(unsigned i=0;i<8;i++) setup_bytes[i]=packet[i];
            setup_valid=1;
        } else if(kind==2 && ep==0 && ctrl_phase==LINE_DATA && n==7) {
            for(unsigned i=0;i<7;i++) line_tmp[i]=packet[i];
            line_valid=1;
        } else if(kind==2 && ep==1 && configured && n<=64) {
            ++diag.bulk_out;
#ifdef UPDATER
            msc_out(packet,n);
#else
            for(unsigned i=0;i<n;i++){
                const char *s=command_byte(&command,packet[i]);
                if(s) usb_send_text(s);
            }
#endif
        }
    }
}
static void bulk_kick(void) {
#ifdef UPDATER
    if(!configured || bulk_busy || halt_in) return;
    if(!txn) txn=msc_in(tx)+1;
    if(txn && in_packet(1,tx,(unsigned)(txn-1))) {txn=0;bulk_busy=1;}
    return;
#endif
    if(!configured || bulk_busy || halt_in || qhead==qtail) return;
    unsigned t=qtail,n=0;uint8_t packet[64];
    while(t!=qhead && n<64){packet[n++]=queue[t];t=(t+1)&2047u;}
    if(in_packet(1,packet,n)) {qtail=t;bulk_busy=1;}
}
void usb_poll(void) {
    uint32_t s=G(0x14);
    diag.gintsts=s;diag.dsts=DSTS;diag.crs=R(CRS+8);
    diag.dcfg=DCFG;diag.ctrl_phase=ctrl_phase;
    if(s&USBRST) {
        bus_reset();G(0x14)=USBRST;
        if(diag.error) return;
    }
    if(s&ENUMDNE) {
        IN(0,EPCTL)&=~3u;
        OUT(0,EPCTL)&=~3u;
        DCTL|=B(8);
        diag.stage=7;
        G(0x14)=ENUMDNE;
    }
    if(G(0x14)&RXFLVL) rx_poll();
    if(diag.stage>=6) {
        uint32_t o=OUT(0,EPINT),i=IN(0,EPINT);
        diag.ep0_out=o;diag.ep0_in=i;
        if(o&STUP) {
            /* A new SETUP supersedes any prior control transfer. */
            OUT(0,EPINT)=o&0xfb7fu;
            IN(0,EPINT)=i&0xfb7fu;
            handle_setup();
        } else {
            if(i&XFRC) {IN(0,EPINT)=XFRC;in0_done();}
            if(o&XFRC) {OUT(0,EPINT)=XFRC;out0_done();}
            if(o&0xfb76u) OUT(0,EPINT)=o&0xfb76u;
            if(i&0xfb7eu) IN(0,EPINT)=i&0xfb7eu;
        }
    }
    if(configured) {
        uint32_t o=OUT(1,EPINT),i=IN(1,EPINT);
        if(o&XFRC){OUT(1,EPINT)=XFRC;if(!halt_out)out_arm(1);}
        if(i&XFRC){IN(1,EPINT)=XFRC;bulk_busy=0;++diag.bulk_in;}
        if(o&0xfb7eu)OUT(1,EPINT)=o&0xfb7eu;
        if(i&0xfb7eu)IN(1,EPINT)=i&0xfb7eu;
        bulk_kick();
    }
    G(0x14)=s&(B(11)|B(31)|B(3)|B(1));
}
