# Writes raw RGBA sidecars of the satellite tiles and Earth textures (rows bottom-up like a GPU texture) into <outdir>, for
# Node raster tests that cannot decode WebP. Never write these into dist/.
# Usage: python3 scripts/terrain/raw.py <outdir>
import json,os,sys
from PIL import Image
out=sys.argv[1];os.makedirs(out,exist_ok=True);src='dist/assets/satellite'
for t in json.load(open(os.path.join(src,'satellite.json')))['tiles'].values():
 im=Image.open(os.path.join(src,t['file'])).convert('RGBA').transpose(Image.FLIP_TOP_BOTTOM)
 open(os.path.join(out,t['file']+'.rgba'),'wb').write(im.tobytes());json.dump({'w':im.width,'h':im.height},open(os.path.join(out,t['file']+'.json'),'w'))
for f in ['earth-day.jpg','earth-bump-roughness-clouds.jpg']:
 im=Image.open(os.path.join('dist/assets/earth',f)).convert('RGBA').transpose(Image.FLIP_TOP_BOTTOM)
 open(os.path.join(out,f+'.rgba'),'wb').write(im.tobytes());json.dump({'w':im.width,'h':im.height},open(os.path.join(out,f+'.json'),'w'))
