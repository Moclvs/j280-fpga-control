"""Numerical capture-candidate map, not a formal invariance certificate."""
from pathlib import Path
import hashlib
import itertools
import json
from capture_brake69_reference import feasible

HERE=Path(__file__).resolve().parent
THETA=list(range(-6144,3072+1,512))
OMEGA=list(range(49152,114688+1,4096))
VELOCITY=list(range(-1280,1280+1,256))
POSITION=list(range(-65536,65536+1,16384))
SHAPE=(18,16,10,8)

def main():
    vertices={};count=0
    for a,b,c,d in itertools.product(range(19),range(17),range(11),range(9)):
        vertices[a,b,c,d]=feasible(THETA[a],OMEGA[b],POSITION[d],VELOCITY[c]);count+=1
    bits=0;accepted=0
    for a,b,c,d in itertools.product(range(18),range(16),range(10),range(8)):
        yes=all(vertices[a+da,b+db,c+dc,d+dd] for da,db,dc,dd in itertools.product((0,1),repeat=4))
        index=(((a*16+b)*10+c)*8+d)
        if yes:bits|=1<<index;accepted+=1
    report=dict(kind='numerically_screened_braking_capture_candidates_not_formal_proof',shape=SHAPE,
        theta_bam=THETA,omega_q8=OMEGA,velocity_q8=VELOCITY,position_q8=POSITION,
        bits_hex=f'{bits:08192x}',vertices=count,accepted_cells=accepted,
        rule='A cell is admitted only if all 16 grid vertices pass all three braking-model checks. Interior is not formally certified.',
        reference_sha256=hashlib.sha256((HERE/'capture_brake69_reference.py').read_bytes()).hexdigest(),
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    (HERE/'capture69_lut.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print('Generated capture map:',accepted,'/',18*16*10*8,'candidate cells;',count,'vertices')

if __name__=='__main__':main()
