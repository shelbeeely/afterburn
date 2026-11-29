"""Side-by-side labelled contact sheet: python3 sheet.py out.png before.png after.png ..."""
import sys
from PIL import Image, ImageDraw
out, files = sys.argv[1], sys.argv[2:]
h = 480
ims = [Image.open(f).convert('RGB') for f in files]
ims = [i.resize((int(i.width * h / i.height), h)) for i in ims]
sheet = Image.new('RGB', (sum(i.width for i in ims), h + 16)); draw = ImageDraw.Draw(sheet); x = 0
for f, i in zip(files, ims):
    sheet.paste(i, (x, 16)); draw.text((x + 2, 2), '/'.join(f.split('/')[-2:]), fill=(255, 255, 0)); x += i.width
sheet.save(out)
