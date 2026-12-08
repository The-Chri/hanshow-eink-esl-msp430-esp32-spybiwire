import sys,struct
mem=bytearray(open('flash.bin','rb').read()); BASE=0x8000
def w(a): return mem[a-BASE]|mem[a-BASE+1]<<8
regs=['pc','sp','sr','cg']+['r%d'%i for i in range(4,16)]
I={4:'mov',5:'add',6:'addc',7:'subc',8:'sub',9:'cmp',0xa:'dadd',0xb:'bit',0xc:'bic',0xd:'bis',0xe:'xor',0xf:'and'}
II=['rrc','swpb','rra','sxt','push','call','reti','?']
J=['jne','jeq','jnc','jc','jn','jge','jl','jmp']
def src(As,r,a,bw):
    if r==3: return ['#0','#1','#2','#-1'][As],a
    if r==2 and As==2: return '#4',a
    if r==2 and As==3: return '#8',a
    if As==0: return regs[r],a
    if As==1:
        x=w(a);a+=2
        if r==2: return '&0x%04x'%x,a
        if r==0: return '0x%04x'%((a-2+x)&0xffff),a
        return '%d(%s)'%(x if x<0x8000 else x-0x10000,regs[r]),a
    if As==2: return '@'+regs[r],a
    if r==0: x=w(a);a+=2; return '#0x%04x'%x,a
    return '@%s+'%regs[r],a
def dst(Ad,r,a):
    if Ad==0: return regs[r],a
    x=w(a);a+=2
    if r==2: return '&0x%04x'%x,a
    if r==0: return '0x%04x'%((a-2+x)&0xffff),a
    return '%d(%s)'%(x if x<0x8000 else x-0x10000,regs[r]),a
def one(a):
    o=w(a);n=a+2
    if o>>12 in I:
        s=(o>>8)&15;Ad=(o>>7)&1;bw=(o>>6)&1;As=(o>>4)&3;d=o&15
        S,n=src(As,s,n,bw);D,n=dst(Ad,d,n)
        return n,'%s%s %s,%s'%(I[o>>12],'.b' if bw else '',S,D)
    if o>>13==1:
        off=o&0x3ff
        if off&0x200: off-=0x400
        return n,'%s 0x%04x'%(J[(o>>10)&7],(a+2+2*off)&0xffff)
    if o>>10==4:
        op=(o>>7)&7;bw=(o>>6)&1;As=(o>>4)&3;r=o&15
        S,n=src(As,r,n,bw); return n,'%s%s %s'%(II[op],'.b' if bw else '',S)
    return n,'.word 0x%04x'%o
def run(start,end):
    a=start;out=[]
    while a<end:
        n,t=one(a); out.append('%04x: %s'%(a,t)); a=n
    return out
if __name__=='__main__':
    s=int(sys.argv[1],16);e=int(sys.argv[2],16)
    print('\n'.join(run(s,e)))
