#pragma once
#include <stdint.h>
typedef struct {
    volatile uint32_t magic,version,heartbeat,inverse,stage,error,gintsts,dsts;
    volatile uint32_t resets,setups,bulk_out,bulk_in,setup0,setup1,pwr,crs;
    volatile uint32_t core_id,rcc_cr,usb_clock,config,control,rx_status,ep0_in,ep0_out;
    volatile uint32_t addr_writes,addr_acks,ctrl_in_complete,ctrl_out_complete,stalls,last_action,dcfg,ctrl_phase;
    volatile uint32_t lcd_state,lcd_count,lcd_up_idle,lcd_down_idle;
    volatile uint32_t lcd_up[14],lcd_down[14];
    volatile uint32_t fault_pc,fault_lr,fault_cfsr,fault_hfsr,fault_bfar,fault_mmfar,fault_psr;
} Diag;
extern Diag diag;
void usb_init(void);
void usb_poll(void);
void usb_send_text(const char *s);
int  usb_idle(void);          /* 1 = everything is sent. A full queue drops whole lines */
void tick(void);
void delay_ms(unsigned n);
void usb_detach(void);       /* updater only */
