#pragma once
const void* store_ptr(int slot);                              /* where slot 0..31 lives (2048 bytes each) */
int store_write(int slot,const void*buf,unsigned len);        /* erase + write + verify; 0 = ok */
