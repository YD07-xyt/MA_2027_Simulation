"""RMUC 2027 PVC finishes. Figure coordinates come from rules v1.0.0, fig. 4-1."""

from io import BytesIO

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFont


W, H = 3584, 2048
WHITE = (245, 244, 238)
RED, BLUE = (231, 64, 60), (38, 81, 223)
ATLAS_WIDTH = 4096

# The last 512 pixels are ramps for non-planar surfaces. Each row represents
# one CAD colour, with U controlling ambient visibility at that vertex.
def finish_uv(points, rows, visibility, count, span):
    uv = np.empty((len(points), 2))
    sheet = rows < 0  # -2 for ground, -1 for raised PVC
    uv[sheet, 0] = points[sheet, 0] / span[0] * (W/ATLAS_WIDTH)
    uv[sheet, 1] = .5*(rows[sheet]+3 - points[sheet, 1]/span[1])
    uv[~sheet, 0] = (W + 16 + 479*visibility) / ATLAS_WIDTH
    uv[~sheet, 1] = (rows[~sheet]+.5)/count
    return uv


def pvc(raised):
    """Two densities of printed PVC, with roll seams and a fine stippled finish."""
    rng = np.random.default_rng(2027 + int(raised))
    tone = np.full((H, W), 152 if raised else 58, dtype=np.float32)
    for pitch, spread in [(60, 6), (16, 4), (4, 3), (1, 7)]:
        noise = rng.standard_normal((H//pitch, W//pitch), dtype=np.float32)
        tone += np.asarray(Image.fromarray(noise).resize((W, H), Image.Resampling.BICUBIC)) * (
            spread if raised or pitch == 1 else spread * .25)
    if raised:
        squares = rng.normal(0, 5, (16, 28)).astype(np.float32)
        tone += np.asarray(Image.fromarray(squares).resize((W, H), Image.Resampling.NEAREST))
        tone[:, ::128] -= 13
        tone[::128] -= 13
    else:
        tone[:, ::256] -= 5
        tone[rng.random(tone.shape) < .025] += 32
    # The 15 m playing area is centered on the 16.003 m CAD base.
    tone[:64] *= .48
    tone[-64:] *= .48
    tone = np.clip(np.rint(tone/2)*2, 0, 255).astype('uint8')
    return Image.fromarray(tone).convert('RGB')


def markings(image, raised):
    # Register the 981 x 559 overhead reference on the 28 m sidelines and centerline.
    # Each half is redrawn in its own team colour, rotated around the field centre.
    draw = ImageDraw.Draw(image)
    for team in (RED, BLUE):
        def point(x, y):
            u, v = round((x-63.5)*W/871), round((y-25.5)*H/497)
            return (u, v) if team == RED else (W-1-u, H-1-v)

        def stripe(path, color=WHITE, width=5):
            draw.line([point(x, y) for x, y in path], color, width, joint='curve')

        def text(x, y, label, width, height):
            font = ImageFont.truetype('LiberationSans-BoldItalic.ttf', 80)
            tile = Image.new('L', (1200, 120))
            ImageDraw.Draw(tile).text((5, 0), label, font=font, fill=255)
            tile = tile.crop(tile.getbbox()).resize((width, height), Image.Resampling.LANCZOS)
            if team == BLUE:
                tile = tile.transpose(Image.Transpose.ROTATE_180)
            u, v = point(x, y)
            image.paste(WHITE, (u-width//2, v-height//2, u-width//2+width, v-height//2+height), tile)

        def step(x, y):
            stripe([(x-4, y+2), (x-1, y+2), (x-1, y), (x+1, y), (x+1, y-2), (x+4, y-2)], width=7)

        def service(x, y):
            stripe([(x-5, y-7), (x-5, y-4), (x-3, y-2), (x-1, y-4), (x-1, y-7)], width=5)
            stripe([(x-3, y-2), (x-3, y+6)], width=6)
            stripe([(x+4, y-7), (x+4, y)], width=4)
            stripe([(x+4, y), (x+4, y+6)], width=10)

        if not raised:
            # Home end, low platform, central approaches and service boundaries.
            for i in range(6):
                stripe([(64, 260+i*6), (194 if i in (1, 2, 3) else 154, 260+i*6)], team, 5)
            stripe([(89, 250), (89, 238), (133, 213), (195, 248), (195, 262)])
            stripe([(89, 298), (89, 310), (133, 336), (195, 301), (195, 287)])
            stripe([(252, 238), (247, 238), (229, 274), (247, 311), (252, 311)], width=4)
            stripe([(284, 238), (289, 238), (308, 274), (289, 311), (284, 311)], width=4)
            stripe([(350, 231), (329, 231), (323, 237), (323, 313), (329, 319), (350, 319)], width=4)
            stripe([(63.5, 408), (147, 408), (167, 421)])
            stripe([(341, 406), (365, 406)], width=4)
            stripe([(117, 59), (120, 62), (120, 76), (116, 79)], width=4)
            step(338, 275)
            service(129, 472)
            continue

        # Road, stepped platform and ridge borders. Preserve gaps at the crossings.
        stripe([(451, 44), (162, 44), (162, 167), (303, 167), (367, 75), (451, 75)], team, 5)
        stripe([(175, 390), (175, 505), (452, 505)], team, 5)
        stripe([(175, 391), (273, 391)], team, 5)
        stripe([(223, 504), (223, 435), (300, 435)], team, 5)
        stripe([(371, 474), (452, 474)], team, 5)
        stripe([(456, 113), (384, 215), (384, 230)], team, 5)
        stripe([(384, 318), (384, 347), (397, 377)], team, 5)
        stripe([(456, 124), (456, 160), (441, 182)])
        stripe([(428, 202), (411, 226), (411, 337), (432, 384)])
        stripe([(432, 412), (419, 425), (395, 425)])
        stripe([(399, 364), (417, 364)], width=4)
        stripe([(440, 101), (440, 78)], width=4)
        stripe([(468, 71), (468, 48)], width=4)
        stripe([(116, 94), (83, 94), (71, 106), (71, 151), (82, 162), (116, 162)], team, 5)
        stripe([(123, 94), (132, 94), (140, 103), (140, 112)], team, 5)
        stripe([(123, 162), (132, 162), (140, 153), (140, 144)], team, 5)
        stripe([(257, 260), (279, 260), (284, 269)], team, 5)
        stripe([(253, 274), (260, 287)], team, 5)
        stripe([(276, 287), (284, 274)], team, 5)
        stripe([(508, 239), (473, 229), (440, 256), (440, 269), (460, 286)], team, 5)
        stripe([(241, 442), (291, 442)], (67, 67, 70), 6)
        for i in range(10):
            stripe([(227+i*7.48, 442), (227+i*7.48, 502)], (207, 207, 210), 4)
        for x, y in [(397, 275), (486, 59), (486, 91), (325, 431), (354, 426), (354, 455)]:
            step(x, y)
        stripe([(304, 440), (304, 424), (308, 421), (333, 421), (337, 425), (337, 441)], width=4)
        stripe([(339, 418), (365, 418)], width=4)
        stripe([(339, 470), (365, 470)], width=4)
        text(238, 53, 'ROBOMASTER 2027', 580, 29)
        text(105, 126, 'R', 78, 78)
        service(434, 191)
        service(430, 398)


def atlas(shadows, colors):
    image = Image.new('RGB', (ATLAS_WIDTH, H*2))
    for raised in (False, True):
        sheet = pvc(raised)
        markings(sheet, raised)
        shaded = ImageChops.multiply(sheet, shadows[raised].convert('RGB'))
        image.paste(shaded, (0, H if raised else 0))
    brightness = .52 + .48*np.clip((np.arange(ATLAS_WIDTH-W)-16)/479, 0, 1)
    strip = np.rint(colors[:, None, :]*brightness[None, :, None]).astype('uint8')
    image.paste(Image.fromarray(strip).resize((ATLAS_WIDTH-W, 2*H), Image.Resampling.NEAREST), (W, 0))
    stream = BytesIO()
    image.save(stream, 'PNG')
    return stream.getvalue()
