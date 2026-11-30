# Prints the bake-plates.py arguments for one shot and camera offset from shots.json.
# Usage: python3 scripts/plates/shot_args.py <shot> <offset> [ppd override]
import json,os,sys
shot,o=sys.argv[1],float(sys.argv[2]);s=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'shots.json')))[shot]
cam=[str(eval(v,{'o':o})) for v in s['camera'].split(',')]
args=['--camera',','.join(cam+s['look'].split(',')+['40']),'--lon',s['lon'],'--lat',s['lat'],'--ppd',str(sys.argv[3] if len(sys.argv)>3 and sys.argv[3] else s['ppd'])]
if 'grassCenter' in s:args+=['--grassCenter',s['grassCenter'],'--grassRadius',str(s['grassRadius'])]
print(' '.join(f"'{a}'" for a in args))
