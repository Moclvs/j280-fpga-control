"""Validate actual 50MHz/115200 RTL UART output against independent vectors."""
from pathlib import Path
import hashlib,json,subprocess,sys
from sim_tools import icarus
ROOT=Path(__file__).resolve().parents[2]
SIM=ROOT/'projects/V50/sim'; SRC=ROOT/'projects/V50/src'
OUT=ROOT/'docs/reports/v87/telemetry'; OUT.mkdir(parents=True,exist_ok=True)
IV, VVP = icarus()
def run(name,cmd):
    p=subprocess.run(list(map(str,cmd)),cwd=SIM,capture_output=True,text=True,errors='replace')
    (OUT/(name+'.log')).write_text(p.stdout+p.stderr,encoding='utf-8')
    print(p.stdout+p.stderr,flush=True)
    assert p.returncode==0,(name,p.returncode)
run('compile',[*IV,'-g2012','-s','telemetry71_tb','-o',OUT/'telemetry71.vvp',SIM/'telemetry71_tb.v',SRC/'v50_telemetry.v',ROOT/'projects/TEST/src/uart_tx.v'])
run('simulation',[VVP,OUT/'telemetry71.vvp'])
raw=(SIM/'telemetry71_uart.bin').read_bytes()
assert len(raw)==261*32
words=lambda x: [(int(x)&65535)>>8,int(x)&255]
expected=[]
for i in range(261):
    if i<260:
        seq=i%256;mode=i%5;code=1000+i;enc=10000+3*i;psi=-12000+31*i
        w=32767 if i%2 else -32768;u=240 if i%2 else -240;energy=7000+i
        flags=0x10|((i%4)<<2)|(i%3)
        keys=1<<(i%28)
        if i:keys|=1<<((i-1+7)%28)
        if i==43:keys|=0x08000000
        pos=-116 if i%2 else 116;target=-32768+i*251;phase=65530+i*25
    else:
        seq=mode=energy=w=u=keys=pos=target=phase=0;code=952;enc=1234;psi=-32768;flags=0x10
    a=[0xa5,0x5a,seq,mode,*words(code),*words(enc),*words(psi),*words(w),*words(u),*words(energy)]
    b=[0xa6,0x6a,seq,flags,*keys.to_bytes(4,'big'),*words(pos),*words(target),*words(phase)]
    for frame in (a,b):
        chk=0
        for byte in frame[2:]:chk^=byte
        frame.append(chk)
    got=list(raw[i*32:(i+1)*32]);assert got==a+b,(i,got,a+b)
    expected.append(dict(seq=seq,flags=flags,key_mask=keys,pos_target=pos,arm_target_q4=((target+32768)%65536)-32768,phase=phase%65536))
times=[list(map(int,line.split())) for line in (SIM/'telemetry71_timing.txt').read_text().splitlines()]
# Verilog %t is picoseconds; the UART physical frame budget is 3ms.
lengths=[(end-start)/1e9 for start,end in times]
assert max(lengths)<3
assert all(abs((times[i+1][0]-times[i][0])/1e9-3)<1e-8 for i in range(259))
for name in ('telemetry71_uart.bin','telemetry71_timing.txt'):(OUT/name).write_bytes((SIM/name).read_bytes())
(OUT/'expected.json').write_text(json.dumps(expected,indent=2))
files=[Path(__file__),SIM/'telemetry71_tb.v',SRC/'v50_telemetry.v',SRC/'top_v50.v',ROOT/'projects/TEST/src/uart_tx.v',OUT/'telemetry71_uart.bin']
result=dict(passed=True,frames=261,bytes=len(raw),frame_period_ms=3,max_pair_wire_duration_ms=max(lengths),remaining_ms=3-max(lengths),source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},scope='Wire-level RTL decoding; no hardware; 260 regular frames plus reset frame; event-before/busy/same-strobe preservation; signed words; both checksums; sequence and phase wraps')
(OUT/'result.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
