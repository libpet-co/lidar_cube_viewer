import json, sys, os
from pathlib import Path
from types import SimpleNamespace
from v02_batch import SLOTS, valid_bounds
from v03_selection import prepare
report_path = Path(sys.argv[1]).resolve()
data = Path(sys.argv[2]).resolve()
out = Path(sys.argv[3]).resolve()
report = json.loads((report_path/'validation.json').read_text(encoding='utf-8'))
views=[]
for case in report['cases']:
    views.append(SimpleNamespace(slot=case['slot'], bag=data/case['bag'], bounds=valid_bounds(case['bounds'])))
obs,record = prepare(views, report['params'], print, lambda:False, pool=None, face_first=True)
out.mkdir(parents=True, exist_ok=True)
summary={'report':str(report_path),'record':record,'slots':{}}
for slot,(clouds,planes,stats,pairs) in obs.items():
    sslot={}
    for side,sensor in stats.items():
        faces=[]
        for k,v in enumerate(sensor.get('face_votes', [])):
            st=v.get('stability') or {}
            faces.append({'plane':k+1,'votes':v.get('votes'),'confirmed':v.get('confirmed'),
                          'seed_normal_std_deg':v.get('seed_normal_std_deg'),
                          'seed_offset_std_mm':v.get('seed_offset_std_mm'),
                          'seed_normal_p95_deg':v.get('seed_normal_p95_deg'),
                          'seed_offset_p95_mm':v.get('seed_offset_p95_mm'),
                          'winning_normal_std_deg':v.get('winning_normal_std_deg'),
                          'winning_offset_std_mm':v.get('winning_offset_std_mm'),
                          'stability':st})
        sslot[side]=faces
    summary['slots'][slot]=sslot
(out/'plane_stability.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
print(json.dumps({'output':str(out/'plane_stability.json'),'slots':len(summary['slots'])},ensure_ascii=False))

