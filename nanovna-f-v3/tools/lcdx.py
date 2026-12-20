# JoAT SDR firmware for the NanoVNA-F V3 - https://j0at.com
# Copyright (C) 2026 JoAT. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE)
# Usage: DIS=<objdump listing of a stock update.bin> BIN=<that update.bin> python3 lcdx.py <routine address> [delay function address]
# Make the listing with:
#   llvm-objcopy -I binary -O elf32-littlearm --rename-section .data=.text,alloc,load,code update.bin s.elf
#   llvm-objdump -d --triple=thumbv7em --adjust-vma=0x08010000 s.elf > s.dis
# Walk a stock panel-setup routine in the objdump listing and record the (register, value) writes
# it makes to the screen bus (command 0x60000000, data 0x6xxxxxxx), straight-line code only.
import re,sys,struct
import os
if 'DIS' not in os.environ or 'BIN' not in os.environ: sys.exit('set DIS and BIN (see the comment at the top)')
dis=open(os.environ['DIS']).read().splitlines()
bin_=open(os.environ['BIN'],'rb').read(); BASE=0x08010000
lines={}
order=[]
for l in dis:
    m=re.match(r'\s*([0-9a-f]+):\s+(?:[0-9a-f]{4} ?){1,2}\s+(\S+)\s*(.*)',l)
    if m: a=int(m.group(1),16); lines[a]=(m.group(2),m.group(3).split('@')[0].split('<')[0].strip()); order.append(a)
idx={a:i for i,a in enumerate(order)}
def lit(a): return struct.unpack_from('<I',bin_,a-BASE)[0]
DELAY=int(sys.argv[2],16) if len(sys.argv)>2 else 0x80298b4
def run(start):
    R={}; out=[]; i=idx[start]; unk=set()
    def val(t):
        t=t.strip()
        if t.startswith('#'): return int(t[1:],0)
        return R.get(t)
    while True:
        a=order[i]; op,args=lines[a]; i+=1
        A=[x.strip() for x in re.split(r',(?![^\[]*\])',args)] if args else []
        if op in('mov','movs','mov.w','movw'):
            v=val(A[1]); R[A[0]]=v
        elif op in('movt',): R[A[0]]=((R.get(A[0]) or 0)&0xffff)|(int(A[1][1:],0)<<16)
        elif op in('adds','add','add.w','subs','sub','sub.w','orr','orr.w'):
            if len(A)==2: x,y=R.get(A[0]),val(A[1])
            else: x,y=val(A[1]),val(A[2])
            if x is None or y is None: R[A[0]]=None
            else: R[A[0]]=(x+y if op.startswith('add') else x-y if op.startswith('sub') else x|y)&0xffffffff
        elif op in('lsls','lsl','lsl.w','lsrs','lsr','lsr.w'):
            if len(A)==2: x,y=R.get(A[0]),val(A[1])
            else: x,y=val(A[1]),val(A[2])
            R[A[0]]=None if x is None or y is None else ((x<<y)&0xffffffff if op.startswith('lsl') else x>>y)
        elif op in('uxth',): x=R.get(A[1]); R[A[0]]=None if x is None else x&0xffff
        elif op in('ldr','ldr.w') and 'pc' in A[1]:
            off=int(re.search(r'#(0x[0-9a-f]+|\d+)',A[1]).group(1),0); R[A[0]]=lit(((a+4)&~3)+off)
        elif op in('strh','strh.w'):
            base=re.match(r'\[(\w+)(?:, #(\S+))?\]',A[1]); addr=(R.get(base.group(1)) or 0)+(int(base.group(2),0) if base.group(2) else 0)
            v=R.get(A[0])
            if addr==0x60000000: out.append(('C',v))
            elif addr>>28==6: out.append(('D',v))
            else: unk.add('strh?'+hex(addr))
        elif op in('bl',):
            t=int(A[0],16)
            if t==DELAY: out.append(('W',R.get('r0')))
            else: out.append(('CALL',hex(t),R.get('r0')))
            for r in('r0','r1','r2','r3','r12'): R[r]=None
        elif op.startswith('pop') or (op=='bx' and A[0]=='lr'): break
        elif op.startswith('push') or op=='nop': pass
        elif op in('b','b.w'): i=idx[int(A[0],16)]
        else: unk.add(op+' '+args)
    return out,unk
if __name__=='__main__':
    out,unk=run(int(sys.argv[1],16))
    print('unknown:',sorted(unk)[:20],file=sys.stderr)
    t=[]; cur=None
    for e in out:
        if e[0]=='C':
            if cur is not None: t+=[0xFFFE,cur]
            cur=e[1]
        elif e[0]=='D': t+=[cur,e[1]]; cur=None
        elif e[0]=='W':
            if cur is not None: t+=[0xFFFE,cur]; cur=None
            t+=[0xFFFF,e[1]]
        else: print('call',e,file=sys.stderr)
    if cur is not None: t+=[0xFFFE,cur]
    print(','.join('0x%04X'%x if x is not None else 'NONE' for x in t))
