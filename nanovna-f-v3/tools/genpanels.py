# JoAT SDR firmware for the NanoVNA-F V3 - https://j0at.com
# Copyright (C) 2026 JoAT. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE)
# Generate lcd_panels.c: every NT35510-style panel set the stock 0.6.0 firmware has, in this firmware's table format.
import subprocess,sys,os
# Usage: DIS060=.. BIN060=.. DIS063=.. BIN063=.. python3 genpanels.py ../lcd_panels.c
#   (listings and stock 0.6.0 / 0.6.3 update.bin files; see lcdx.py for making a listing)
for k in ('DIS060','BIN060','DIS063','BIN063'):
    if k not in os.environ: sys.exit('set '+k)
sets=[('lcd_nt_default','8019200','screen ID 00 80 00 without lcd.txt, and every ID stock does not know'),
      ('lcd_nt_alt','8014fec','screen ID 00 80 00 when the stock drive holds lcd.txt = "1" (factory flag for that glass)'),
      ('lcd_nt_a0','80163ac','screen ID A0 80 xx'),
      ('lcd_nt_82','8017350','screen ID xx 82 xx'),
      ('lcd_nt_b0','801826c','screen ID B0 80 00 (the set V1.0-V1.6 beta 1 always sent)'),
      ('lcd_nt_t2','80150e8','screen ID 00 80 00, type 2 (added in stock 0.6.3: lcd.txt = "2" or backup register DR10 = 2)')]
V063={'80150e8'}
out=['/* JoAT SDR firmware for the NanoVNA-F V3 - https://j0at.com',
     '   Copyright (C) 2026 JoAT. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE) */',
     '/* Panel register sets, generated from the stock 0.6.0 and 0.6.3 firmware\'s start-up routines (tools/genpanels.py).',
     '   Stock picks one by the screen ID read from registers 0x0400..0x0402; see lcd_start() in main.c.',
     '   Format: register, value. Value 0xFFFE = send the register as a command with no data.',
     '   0xFFFF, n = wait n ms. 0xFFFF, 0xFFFF = end. */',
     '#include <stdint.h>']
for name,addr,what in sets:
    import os
    env=dict(os.environ)
    if addr in V063: env.update(DIS=os.environ['DIS063'],BIN=os.environ['BIN063']); args=[addr,'802a788']
    else: env.update(DIS=os.environ['DIS060'],BIN=os.environ['BIN060']); args=[addr]
    t=subprocess.run([sys.executable,'-I','lcdx.py']+args,capture_output=True,text=True,env=env).stdout.strip().split(',')
    t=[int(x,16) for x in t]; o=[]
    i=0
    while i<len(t):
        r,v=t[i],t[i+1]; i+=2
        if r==0xFFFE:
            o+=[v,0xFFFE]
            if v==0x1100 and i<len(t) and t[i]==0xFFFF: t[i+1]=max(t[i+1],150)
        else: o+=[r,v]
    o+=[0xFFFF,0xFFFF]
    if name=='lcd_nt_t2': last_t2=list(o)
    out.append(f'/* {what}: stock {"0.6.3" if addr in V063 else "0.6.0"} routine 0x0{addr} */')
    out.append(f'const uint16_t {name}[] = {{')
    for k in range(0,len(o),16): out.append('  '+', '.join('0x%04X'%x for x in o[k:k+16])+',')
    out.append('};')
# TYPE2 BRIGHT: TYPE2 with the ALT set's gamma reference voltages (first writes of BC01/02, BD01/02 = 86 6A)
t2=globals()['last_t2']; patch={0xBC01:0x86,0xBC02:0x6A,0xBD01:0x86,0xBD02:0x6A}; o=[]; done=set()
for i in range(0,len(t2),2):
    r,v=t2[i],t2[i+1]
    if r in patch and r not in done: v=patch[r]; done.add(r)
    o+=[r,v]
out.append("/* TYPE2 BRIGHT: the TYPE2 set with the ALT set's gamma reference voltages (BC01/02, BD01/02 = 86 6A instead of 78 1A).")
out.append("   Experimental, for a TYPE2 panel that looks dim. Not chosen automatically. */")
out.append('const uint16_t lcd_nt_t2b[] = {')
for k in range(0,len(o),16): out.append('  '+', '.join('0x%04X'%x for x in o[k:k+16])+',')
out.append('};')
open(sys.argv[1],'w').write('\n'.join(out)+'\n')
