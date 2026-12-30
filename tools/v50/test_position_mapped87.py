"""Compare the history writer in the built Gowin netlist with RTL, using official GW2A primitives."""
import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path

from sim_tools import icarus, gowin_primitives

ROOT = Path(__file__).resolve().parents[2]



def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('build', type=Path)
    args = parser.parse_args()
    compiler, vvp = icarus()
    primitive = gowin_primitives()
    net = (args.build/'projects/V50/impl/gwsynthesis/V50.vg').resolve()
    source = ROOT/'projects/V50/src/ui_core61.v'
    work = ROOT/'docs/reports/v87/mapped_position'
    work.mkdir(parents=True, exist_ok=True)
    def module(text, name):
        return re.search(r'\bmodule\s+'+name+r'\s*\(.*?endmodule', text, re.S)[0]
    def cell_port(body, cell, pin):
        instance = re.search(r'\b'+cell+r'\s*\((.*?)\);', body, re.S)[1]
        return re.search(r'\.'+pin+r'\(([^)]+)\)', instance)[1].strip()
    text = net.read_text()
    mapped = module(text, 'ui87_position_history')
    parent = module(text, 'ui_core61')
    inputs = {cell_port(mapped,'running_s0','CLEAR'): '~rst_n', cell_port(mapped,'running_s0','D'): 'active',
              cell_port(mapped,'running_s0','CLK'): 'clk', cell_port(mapped,'running_s0','CE'): 'done',
              'plot_restart':'restart', 'rs':'rst_n', 'plot_request_q8':'request[15:9]', 'arm_encoder_counts':'enc[15:1]'}
    outputs = {cell_port(mapped,'next_addr_0_s0','CE'):'we_g', 'hist_next':'head_g', 'hist_count':'count_g'}
    # Bind each retained ordinate bit using the actual parent instance connection.
    for i in list(range(7))+list(range(8,15)):
        name=f'hist_data_{i}'
        assert cell_port(parent,'history',name)==f'hist_data[{i}]'
        outputs[name]=f'data_g[{i}]'
    pins = re.findall(r'^(?:input|output)\s+(?:\[[^\]]+\]\s+)?(\w+);',mapped,re.M)
    ports = {**inputs, **outputs}
    assert set(ports) == set(pins), 'Physical ports changed; inspect before using this binding'
    mapped_instance = ','.join(f'.{pin}({ports[pin]})' for pin in pins)
    reference = module(source.read_text(), 'ui87_position_history').replace('module ui87_position_history','module history_rtl',1)
    bench = """
`timescale 1ns/1ps
module bench;
    GSR GSR(.GSRI(1'b1));
    reg clk=0, rst_n=0, done=0, active=0, restart=0;
    reg [15:0] enc=0, request=0;
    wire we_g,we_r; wire [9:0] head_g,head_r; wire [8:0] count_g,count_r;
    wire [15:0] data_g,data_r;
    assign data_g[7]=0; assign data_g[15]=0;
    ui87_position_history gates(PORTS);
    history_rtl rtl(.clk(clk),.rst_n(rst_n),.done(done),.active(active),.restart(restart),
        .encoder_counts(enc),.request_q8(request),.we(we_r),.wd(data_r),.next_addr(head_r),.count(count_r));
    task check;
        begin if ({we_r,head_r,count_r,data_r} !== {we_g,head_g,count_g,data_g} ||
                  ^{we_r,head_r,count_r,data_r} === 1'bx) $fatal(1,"mapped history mismatch i=%0d",i); end
    endtask
    integer i;
    initial begin
        #110; clk=1; #10; clk=0; #10; rst_n=1;
        for(i=0;i<65536;i=i+1) begin
            enc=i; request=i*373+29; done=(i%13!=0); active=(i%13001!=0); restart=(i%19001==0);
            #10; check; clk=1; #10; check; clk=0; #10;
        end
        $display("PASS mapped history 65536 input pairs, pre/post clock checks"); $finish;
    end
endmodule
"""
    tb=work/'history_tb.v'
    tb.write_text(bench.replace('PORTS',mapped_instance)+'\n'+reference+'\n')
    exe=work/'history.vvp'
    subprocess.run([*compiler,'-g2005','-s','bench','-o',exe,tb,net,primitive],check=True,cwd=work)
    result=subprocess.run([vvp,'-n',exe],check=True,capture_output=True,text=True,cwd=work)
    assert 'PASS mapped history 65536' in result.stdout
    (work/'run.log').write_text(result.stdout)
    sha=lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    report=dict(passed=True,compared_pairs=65536,checks_per_pair=2,netlist=str(net),netlist_sha256=sha(net),
                rtl_sha256=sha(source),primitive_sha256=sha(primitive),ports=ports)
    (ROOT/'docs/reports/v87/mapped_position.json').write_text(json.dumps(report,indent=2))
    print(result.stdout)


if __name__=='__main__':
    main()
