from pathlib import Path
import json
TABLE=json.loads(Path(__file__).with_name('capture69_lut.json').read_text())
BITS=int(TABLE['bits_hex'],16)

def candidate(psi,w,x,v):
    sign=1 if w>=0 else -1
    th=psi*sign;om=abs(w);vel=v*sign;pos=x*sign
    if not(-6144<=th<3072 and 49152<=om<114688 and -1280<=vel<1280 and -65536<=pos<65536 and abs(x)<200*256):return False
    a=(th+6144)>>9;b=(om-49152)>>12;c=(vel+1280)>>8;d=(pos+65536)>>14
    index=(((a*16+b)*10+c)*8+d)
    return bool((BITS>>index)&1)
