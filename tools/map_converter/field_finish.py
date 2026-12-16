"""Original illustrative field finish. All markings are texture pixels, never contacts."""

from io import BytesIO
from PIL import Image, ImageDraw
import numpy as np


def atlas():
    # XY projection at 128 px/m. MuJoCo's image origin is at the top of the UV map.
    w, h = 3584, 2048
    rng = np.random.default_rng(2710)
    tone = np.full((h, w), 205., dtype=np.float32)
    for scale, strength in [(110, 9), (27, 6), (5, 4), (1, 8)]:
        noise = rng.normal(size=(h//scale, w//scale)).astype(np.float32)
        tone += np.asarray(Image.fromarray(noise).resize((w, h), Image.Resampling.BICUBIC))*strength
    image = Image.fromarray(np.clip(tone, 0, 255).astype('uint8')).convert('RGB')
    draw = ImageDraw.Draw(image)
    white = (245, 246, 246)
    for west in (True, False):
        color = (250, 77, 61) if west else (55, 154, 255)

        def stripe(points, ink=white, width=4):
            p = [(int(a*128), int((16-b)*128)) for a, b in points]
            if not west:
                p = [(w-a, h-b) for a, b in p]
            draw.line(p, fill=ink, width=width, joint='curve')

        # Layout cues relative to CAD landmarks, not authoritative scoring zones.
        stripe([(0.25, .26), (7.4, .26), (7.85, .26)], color, 7)
        stripe([(8.05, .26), (12.95, .26)], white, 5)
        stripe([(0.25, .26), (.25, 5.7), (.48, 5.93)], color, 7)
        stripe([(3.38, 11.76), (7.8, 11.76), (10.32, 14.8), (10.32, 15.24)], color, 5)
        stripe([(3.3, 15.23), (4.25, 15.23)], white, 6)
        stripe([(3.95, 2.38), (8.23, 2.38), (8.62, 1.98)], color, 5)
        stripe([(10.37, 6.48), (10.37, 9.52), (12.36, 12.58), (13.45, 12.58)], white, 5)
        stripe([(10.22, 6.48), (10.22, 9.57), (12.27, 12.73)], color, 4)
        stripe([(8.88, 6.1), (8.62, 6.36), (8.62, 9.65), (8.88, 9.91)], white, 5)
        for x, y, radius in [(6.56, 8., .87), (2.42, 8., 1.18), (1.34, 12.68, .96)]:
            for k in range(6):
                angles = (np.arange(2)+k) * np.pi/3
                a, b = np.c_[x+radius*np.cos(angles), y+radius*np.sin(angles)]
                stripe([a, a*.86+b*.14], color, 6)
                stripe([a*.78+b*.22, a*.1+b*.9], white, 4)
        for j in range(5):
            stripe([(.38, 7.62+j*.19), (1.01, 7.62+j*.19)], color, 4)
        for x, y in [(4.56, 1.52), (8.25, 1.52), (11.4, 2.94), (14.42, 1.07)]:
            for step in (0, .18):
                stripe([(x+step, y-.12), (x+step+.09, y), (x+step, y+.12)], white, 5)
    stream = BytesIO()
    image.save(stream, 'PNG')
    return stream.getvalue()
