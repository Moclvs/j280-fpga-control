"""Verify the actual RTL frame's top-right version against VERSION, independently of bg ROM."""
import json,sys
from pathlib import Path
import numpy as np
import ui61_gen as G

expected=np.zeros((G.H,G.W),dtype=np.uint8)
G.put_text(expected,744,17,G.FW_VERSION,'bahnschrift.ttf',16,'title')
pal=np.array([G.rgb565(c) for c in G.PAL],dtype=np.uint16)
want=pal[expected[12:45,740:790]]
frame=np.zeros((G.H,G.W),dtype=np.uint16)
for line in Path(sys.argv[1]).read_text().splitlines():
    y,x,v=line.split();frame[int(y),int(x)]=int(v,16)
diff=int(np.sum(frame[12:45,740:790]!=want))
report=dict(version=G.FW_VERSION,compared_pixels=int(want.size),mismatches=diff)
report_dir=G.ROOT/'docs/reports'/G.FW_VERSION.lower()
report_dir.mkdir(parents=True,exist_ok=True)
(report_dir/'version_pixels.json').write_text(json.dumps(report,indent=2))
print(('PASS' if diff==0 else 'FAIL'),'RTL screen version',json.dumps(report))
sys.exit(int(diff!=0))
