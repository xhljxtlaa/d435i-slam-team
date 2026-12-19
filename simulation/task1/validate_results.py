#!/usr/bin/env python3
"""Validate completed paired trials against telemetry and parameter snapshots."""
import argparse,csv,json,re
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('results',type=Path);a=p.parse_args()
def parameters(path):
    values={}
    for line in path.read_text().splitlines():
        match=re.search(r'\b([A-Z][A-Z0-9_]+)\s+\[[^]]+\]\s*:\s*(\S+)',line)
        if match:values[match[1]]=match[2]
    return values
pairs={}
for index in range(1,4):
    b=a.results/f'{index:02d}_baseline';m=a.results/f'{index:02d}_modified'
    bp,mp=parameters(b/'parameters.txt'),parameters(m/'parameters.txt')
    delta={k:[bp.get(k),mp.get(k)] for k in bp.keys()|mp.keys() if bp.get(k)!=mp.get(k)}
    assert 'MPC_Z_VEL_P_ACC' in delta and set(delta) <= {'MPC_Z_VEL_P_ACC','CAL_BARO0_OFF','CAL_BARO1_OFF'},delta
    pairs[str(index)]=delta
    for f in [b,m]:
        result=json.loads((f/'result.json').read_text());assert result['completed']
        rows=list(csv.DictReader((f/'trajectory.csv').open()))
        hold=[r for r in rows if r['phase']=='takeoff_and_hold']
        first=next(i for i,r in enumerate(hold) if r['nav_state']=='14' and r['arming_state']=='2')
        assert all(r['nav_state']=='14' and r['arming_state']=='2' for r in hold[first:]),f
        assert rows[-1]['arming_state']=='1',f
        assert list((f/'rootfs/log').rglob('*.ulg')),f
        assert (f/'parameters.bson').stat().st_size>100,f
(a.results/'parameter_diff.json').write_text(json.dumps(pairs,indent=2))
print('PASS: six flights, continuous Offboard, final disarmed, native logs, single control-gain difference (automatic barometer offsets recorded)')
