# Writes raw RGBA sidecars (<file>.rgba, rows bottom-up like a GPU texture, plus <file>.json) next to
# each plate image, for Node raster tests that cannot decode WebP/PNG. Usage: python3 raw.py <platedir>
import json,sys,os
from PIL import Image
d=sys.argv[1]
for f in json.load(open(os.path.join(d,'plate.json')))['files'].values():
 im=Image.open(os.path.join(d,f)).convert('RGBA').transpose(Image.FLIP_TOP_BOTTOM)
 open(os.path.join(d,f+'.rgba'),'wb').write(im.tobytes());json.dump({'w':im.width,'h':im.height},open(os.path.join(d,f+'.json'),'w'))
