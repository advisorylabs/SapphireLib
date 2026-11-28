"""Code blocks as dark-theme "screenshots": a PNG of the code, syntax-coloured, that can never overrun its box.

The picture is drawn at the size the code needs (9 pt Consolas by default). If its longest line is wider than the
space on the page, the whole picture is scaled down to fit, so the background always covers the code.
"""
import hashlib
import os
import re

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'img', 'code')
FONT = 'C:\\Windows\\Fonts\\consola.ttf'
DPI = 300

BG, GUTTER, INK, DIM = '#1E1E1E', '#252526', '#D4D4D4', '#858585'
COMMENT, KEYWORD, TYPE, STRING, NUMBER, CALL = '#6A9955', '#569CD6', '#4EC9B0', '#CE9178', '#B5CEA8', '#DCDCAA'

KEYWORDS = set('''if else for while return const void double bool int auto class struct public private override
    static constexpr true false namespace using switch case break continue new delete this nullptr'''.split())
TYPES = set('''PID PoseDelta Particle PIDGains MotorFeedforward ParticleFilter ClawAim Page OdometryPage std size_t
    uint32_t int32_t lv_obj_t Button'''.split())
TOKEN = re.compile(r'"[^"]*"|\b\d+\.?\d*\b|[A-Za-z_][A-Za-z_0-9]*|\s+|.')

PAD_X, PAD_Y, GUTTER_CHARS = 0.10, 0.08, 4


def char_w(size_pt):
    return size_pt * 0.55 / 72.0  # Consolas advance, in inches


def line_h(size_pt):
    return size_pt * 1.28 / 72.0


def natural(text, size_pt):
    lines = text.split('\n')
    w = (max(len(l) for l in lines) + GUTTER_CHARS) * char_w(size_pt) + 2 * PAD_X
    h = len(lines) * line_h(size_pt) + 2 * PAD_Y
    return w, h


def geometry(text, size_pt, width):
    """(picture width, picture height) in inches on a page with `width` inches to spare."""
    w, h = natural(text, size_pt)
    if w <= width:
        return width, h  # the dark background runs the full width of the page
    return width, h * width / w


def colours(line):
    """[(text, colour)] for one line."""
    cut = line.find('//')
    hash_cut = line.find('#') if line.lstrip().startswith('#') or '   #' in line else -1
    if hash_cut >= 0 and (cut < 0 or hash_cut < cut):
        cut = hash_cut
    code, comment = (line, '') if cut < 0 else (line[:cut], line[cut:])
    out = []
    tokens = TOKEN.findall(code)
    for i, tok in enumerate(tokens):
        nxt = next((t for t in tokens[i + 1:] if not t.isspace()), '')
        if tok.startswith('"'):
            c = STRING
        elif tok[0].isdigit():
            c = NUMBER
        elif tok in KEYWORDS:
            c = KEYWORD
        elif tok in TYPES:
            c = TYPE
        elif (tok[0].isalpha() or tok[0] == '_') and nxt == '(':
            c = CALL
        else:
            c = INK
        out.append((tok, c))
    if comment:
        out.append((comment, COMMENT))
    return out


def render(text, size_pt, width):
    """Path of the PNG for this code at this page width (cached by content)."""
    os.makedirs(OUT, exist_ok=True)
    nat_w, nat_h = natural(text, size_pt)
    canvas_w = max(nat_w, width)
    key = hashlib.sha1(('%s|%s|%.3f' % (text, size_pt, canvas_w)).encode('utf-8')).hexdigest()[:16]
    path = os.path.join(OUT, key + '.png')
    if os.path.exists(path):
        return path
    px = lambda inches: int(round(inches * DPI))
    font = ImageFont.truetype(FONT, int(round(size_pt * DPI / 72.0)))
    im = Image.new('RGB', (px(canvas_w), px(nat_h)), BG)
    d = ImageDraw.Draw(im)
    adv = font.getlength('M')
    gutter = adv * GUTTER_CHARS
    d.rectangle([0, 0, px(PAD_X) + gutter - adv * 0.6, im.height], fill=GUTTER)
    for n, line in enumerate(text.split('\n')):
        y = px(PAD_Y) + n * px(line_h(size_pt))
        d.text((px(PAD_X) + adv * (GUTTER_CHARS - 1.2) - font.getlength(str(n + 1)), y), str(n + 1), font=font, fill=DIM)
        x = px(PAD_X) + gutter
        for tok, colour in colours(line):
            d.text((x, y), tok, font=font, fill=colour)
            x += adv * len(tok)
    im.save(path)
    return path
