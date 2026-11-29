"""Convert AFTERBURN_FRAME_OUTPUT raw RGBA dumps (*.rgba) under a folder to PNG files."""
import glob, sys
import numpy as np
from PIL import Image
SIZES = ((480, 720), (320, 480), (640, 960))
for f in glob.glob(sys.argv[1] + '/**/*.rgba', recursive=True):
    b = np.fromfile(f, np.uint8); n = b.size // 4
    size = next(((w, h) for w, h in SIZES if w * h == n), None)
    if size is None:
        print('unknown frame size', f, n); continue
    w, h = size
    Image.fromarray(b.reshape(h, w, 4)[:, :, :3]).save(f[:-5] + '.png'); print(f[:-5] + '.png')
