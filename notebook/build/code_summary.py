"""The notebook's one-page Code Summary: a flow diagram of the whole robot program.

    python notebook/build/code_summary.py    -> notebook/Code_Summary.pptx
                                                notebook/Code_Summary.png (preview)

The page is drawn only from what Section G of the notebook documents. Every
box carries the page numbers where that part was researched, chosen, written
or tested, each tinted with the notebook's colour for that design-process step
(page A-1). Page numbers are the notebook's own (the Google Slides copy), not
build_section.py's.

layout() places everything once and is run against two canvases: Slide writes
native shapes (boxes, diamonds, arrows, tags), so the page can be edited in
Google Slides; Plot draws the same thing with matplotlib for the PNG preview.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from lxml import etree  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from pptx import Presentation  # noqa: E402
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE  # noqa: E402
from pptx.enum.text import MSO_ANCHOR, MSO_AUTO_SIZE, PP_ALIGN  # noqa: E402
from pptx.oxml.ns import qn  # noqa: E402
from pptx.util import Inches, Pt  # noqa: E402

import nb  # noqa: E402

plt.rcParams.update({'font.family': 'Arial'})

NUMBER, DATE, TITLE, AUTHOR = 'G-109', '11/13/26', 'Code Summary', 'Cody Paschal'
INTRO = 'Start at 1 and follow the arrows. Each tag is the notebook page where that part was made.'
CITATIONS = 'Citations: No outside sources. Every part is cited on its own page; see pages G-1 through G-108.'

# design-process step: (fill, ink, name in the legend), in the notebook's colour code
STEP = {
    'I': ('#FF0000', '#000000', 'Identify the Problem'),
    'R': ('#FF00FF', '#000000', 'Research'),
    'B': ('#FF9900', '#000000', 'Brainstorm and Pick'),
    'D': ('#FFFF00', '#000000', 'Design and Prototype'),
    'P': ('#00FF00', '#000000', 'Programming'),
    'T': ('#FFFFFF', '#000000', 'Test'),
    'X': ('#000000', '#FFFFFF', 'Robot Iterations'),
}
# the header each cited page carries in the notebook
PAGE = {
    'G-12': 'R', 'G-14': 'P', 'G-16': 'T', 'G-20': 'P', 'G-22': 'P', 'G-23': 'T', 'G-25': 'R', 'G-27': 'B',
    'G-29': 'P', 'G-30': 'T', 'G-32': 'P', 'G-39': 'T', 'G-40': 'B', 'G-41': 'P', 'G-43': 'T', 'G-49': 'D',
    'G-51': 'T', 'G-53': 'P', 'G-59': 'P', 'G-61': 'P', 'G-63': 'P', 'G-64': 'P', 'G-66': 'T', 'G-68': 'I',
    'G-70': 'P', 'G-72': 'I', 'G-74': 'B', 'G-76': 'R', 'G-79': 'D', 'G-81': 'T', 'G-85': 'P', 'G-89': 'X',
    'G-91': 'P', 'G-93': 'B', 'G-95': 'P', 'G-96': 'P', 'G-97': 'T', 'G-101': 'T', 'G-103': 'T',
}

OX, OY = 0.30, 0.30                  # where the diagram sits on the page (there is no header bar)
W = 7.9
ROOM = 9.70 - OY                     # the diagram may run down to just above the citations line
TITLE_PT, BODY_PT, TAG_PT, HEAD_PT, NOTE_PT, LEGEND_PT, INTRO_PT = 9, 8, 7, 9.5, 7.5, 7.5, 9
PADX, PADY = 0.07, 0.06
TAG_W, TAG_H, TAG_GAP = 0.41, 0.165, 0.04
TITLE_GAP, PARA_GAP = 0.03, 0.025
INK, LINE, BAND, DARK, ASK = '#000000', '#000000', '#EEEEEE', '#212121', '#DCE6F5'
ROUND = 0.06


def width_of(text, size, bold=False):
    return nb._width_in(text, size, bold)


def lines_of(text, size, width, bold=False):
    marked = '**%s**' % text if bold else text
    return [''.join(c for c, _ in line).rstrip() for line in nb.wrap(marked, size, width)]


def lh(size):
    return size * 1.2 / 72.0


class Canvas:
    """What both canvases share: the pieces built out of boxes and text."""

    def tag(self, x, y, page):
        fill, ink, _ = STEP[PAGE[page]]
        self.label(x, y, TAG_W, TAG_H, page, TAG_PT, ink, fill, LINE, 0.6)

    def header(self, x, y, w, text, h=0.29):
        self.label(x, y, w, h, text, HEAD_PT, '#FFFFFF', DARK, DARK, 0.9)
        return y + h

    def card(self, x, y, w, title, body, tags, fill='#FFFFFF'):
        """A titled box of plain-language lines with its page tags. Returns its bottom y.

        Tags sit beside the title when they fit there, otherwise in rows along the bottom.
        """
        inner = w - 2 * PADX
        t_lines = lines_of(title, TITLE_PT, inner, True)
        paras = [lines_of(p, BODY_PT, inner) for p in body]
        per_row = max(1, int((inner + TAG_GAP + 0.001) / (TAG_W + TAG_GAP)))
        tag_rows = [tags[i:i + per_row] for i in range(0, len(tags), per_row)]
        tags_w = len(tags) * (TAG_W + TAG_GAP) - TAG_GAP
        beside = bool(tags) and len(t_lines) == 1 and width_of(title, TITLE_PT, True) + 0.12 + tags_w <= inner
        if beside:
            tag_rows = []
        text_h = len(t_lines) * lh(TITLE_PT) + TITLE_GAP + sum(len(p) * lh(BODY_PT) + PARA_GAP for p in paras)
        h = PADY + text_h + (0.04 + len(tag_rows) * (TAG_H + 0.04) if tag_rows else 0) + PADY - 0.02
        self.panel(x, y, w, h, title, body, t_lines, paras, fill)
        if beside:
            for i, page in enumerate(tags):
                self.tag(x + w - PADX - tags_w + i * (TAG_W + TAG_GAP), y + PADY - 0.01, page)
        yy = y + PADY + text_h + 0.04
        for row in tag_rows:
            for i, page in enumerate(row):
                self.tag(x + PADX + i * (TAG_W + TAG_GAP), yy, page)
            yy += TAG_H + 0.04
        return y + h


class Plot(Canvas):
    """The preview: matplotlib, in the diagram's own inches with y running down."""

    def __init__(self, height):
        self.fig = plt.figure(figsize=(W, height))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, W)
        self.ax.set_ylim(height, 0)
        self.ax.axis('off')

    def text(self, x, y, s, size, bold=False, ink=INK, ha='left', va='top', rot=0, italic=False, backed=False):
        self.ax.text(x, y, s, fontsize=size, fontweight='bold' if bold else 'normal', color=ink, ha=ha, va=va,
                     rotation=rot, linespacing=1.2, zorder=6, style='italic' if italic else 'normal',
                     bbox=dict(fc='white', ec='none', pad=0.6) if backed else None)

    def rect(self, x, y, w, h, fill, edge=None, lw=0.9, rounded=True, back=False):
        z = 0 if back else 2
        if rounded:
            self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0,rounding_size=%g' % ROUND, fc=fill,
                                             ec=edge or 'none', lw=lw, zorder=z))
        else:
            self.ax.add_patch(Rectangle((x, y), w, h, fc=fill, ec=edge or 'none', lw=lw, zorder=z))

    def label(self, x, y, w, h, s, size, ink, fill, edge, lw):
        self.rect(x, y, w, h, fill, edge, lw)
        self.ax.patches[-1].set_zorder(4)
        self.text(x + w / 2, y + h / 2, s, size, True, ink, 'center', 'center')

    def panel(self, x, y, w, h, title, body, t_lines, paras, fill):
        self.rect(x, y, w, h, fill, LINE)
        yy = y + PADY
        self.text(x + PADX, yy, '\n'.join(t_lines), TITLE_PT, True)
        yy += len(t_lines) * lh(TITLE_PT) + TITLE_GAP
        for p in paras:
            self.text(x + PADX, yy, '\n'.join(p), BODY_PT)
            yy += len(p) * lh(BODY_PT) + PARA_GAP

    def diamond(self, cx, y, w, h, s):
        self.ax.add_patch(Polygon([(cx, y), (cx + w / 2, y + h / 2), (cx, y + h), (cx - w / 2, y + h / 2)], closed=True,
                                  fc=ASK, ec=LINE, lw=0.9, zorder=2))
        self.text(cx, y + h / 2, s, TITLE_PT, True, ha='center', va='center')

    def path(self, pts, head=True):
        if len(pts) > 2:
            self.ax.plot([p[0] for p in pts[:-1]], [p[1] for p in pts[:-1]], color=LINE, lw=1.1,
                         solid_capstyle='butt', zorder=3)
        self.ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle='-|>' if head else '-', mutation_scale=9,
                                          color=LINE, lw=1.1, shrinkA=0, shrinkB=0, zorder=3))

    def note(self, x, y, s, rot=0):
        self.text(x, y, s, NOTE_PT, ha='center', va='center', rot=rot, italic=True, backed=True)


def _hex(colour):
    return nb._rgb(colour.lstrip('#'))


class Slide(Canvas):
    """The page itself: native shapes, so every box, arrow and tag can be edited in Google Slides."""

    def __init__(self, slide):
        self.slide = slide
        self.shapes = slide.shapes

    def _style(self, shape, fill, edge, lw):
        shape.shadow.inherit = False
        if fill is None:
            shape.fill.background()
        else:
            shape.fill.solid()
            shape.fill.fore_color.rgb = _hex(fill)
        if edge is None:
            shape.line.fill.background()
        else:
            shape.line.color.rgb = _hex(edge)
            shape.line.width = Pt(lw)

    def _frame(self, shape, left=0.0, top=0.0, anchor=MSO_ANCHOR.MIDDLE, wrap_text=False):
        tf = shape.text_frame
        tf.word_wrap = wrap_text
        tf.auto_size = MSO_AUTO_SIZE.NONE
        tf.margin_left = tf.margin_right = Inches(left)
        tf.margin_top = Inches(top)
        tf.margin_bottom = Inches(0)
        tf.vertical_anchor = anchor
        return tf

    def _runs(self, tf, s, size, bold, ink, align, italic=False):
        for i, line in enumerate(s.split('\n')):
            p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
            p.alignment = align
            nb._add_runs(p, line, size, color=ink.lstrip('#'), bold_all=bold)
            for r in p.runs:
                r.font.italic = italic
        return tf

    def _shape(self, kind, x, y, w, h):
        return self.shapes.add_shape(kind, Inches(OX + x), Inches(OY + y), Inches(w), Inches(h))

    def text(self, x, y, s, size, bold=False, ink=INK, ha='left', va='top', rot=0, italic=False, backed=False):
        rows = s.split('\n')
        w = max(width_of(r, size, bold) for r in rows) + 0.06
        h = len(rows) * lh(size) + 0.02
        left = x - w / 2 if ha == 'center' else x
        top = y - h / 2 if va == 'center' else y
        box = self.shapes.add_textbox(Inches(OX + left), Inches(OY + top), Inches(w), Inches(h))
        if backed:
            box.fill.solid()
            box.fill.fore_color.rgb = _hex('#FFFFFF')
        if rot:
            box.rotation = -rot
        self._runs(self._frame(box), s, size, bold, ink, PP_ALIGN.CENTER if ha == 'center' else PP_ALIGN.LEFT, italic)

    def rect(self, x, y, w, h, fill, edge=None, lw=0.9, rounded=True, back=False):
        shape = self._shape(MSO_SHAPE.ROUNDED_RECTANGLE if rounded else MSO_SHAPE.RECTANGLE, x, y, w, h)
        if rounded:
            shape.adjustments[0] = min(0.5, ROUND / min(w, h))
        self._style(shape, fill, edge, lw)
        if back:  # behind everything drawn so far
            tree = shape._element.getparent()
            tree.remove(shape._element)
            tree.insert(2, shape._element)
        return shape

    def label(self, x, y, w, h, s, size, ink, fill, edge, lw):
        shape = self.rect(x, y, w, h, fill, edge, lw)
        self._runs(self._frame(shape), s, size, True, ink, PP_ALIGN.CENTER)

    def panel(self, x, y, w, h, title, body, t_lines, paras, fill):
        shape = self.rect(x, y, w, h, fill, LINE)
        tf = self._frame(shape, PADX, PADY - 0.015, MSO_ANCHOR.TOP, True)
        self._runs(tf, title, TITLE_PT, True, INK, PP_ALIGN.LEFT)
        tf.paragraphs[0].space_after = Pt(TITLE_GAP * 72)
        for para in body:
            p = tf.add_paragraph()
            p.alignment = PP_ALIGN.LEFT
            p.space_after = Pt(PARA_GAP * 72)
            nb._add_runs(p, para, BODY_PT)

    def diamond(self, cx, y, w, h, s):
        shape = self._shape(MSO_SHAPE.DIAMOND, cx - w / 2, y, w, h)
        self._style(shape, ASK, LINE, 0.9)
        self._runs(self._frame(shape), s, TITLE_PT, True, INK, PP_ALIGN.CENTER)

    def path(self, pts, head=True):
        pts = [(Inches(OX + px), Inches(OY + py)) for px, py in pts]
        if len(pts) == 2:
            shape = self.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, pts[0][0], pts[0][1], pts[1][0], pts[1][1])
        else:
            pen = self.shapes.build_freeform(pts[0][0], pts[0][1], scale=1.0)
            pen.add_line_segments(pts[1:], close=False)
            shape = pen.convert_to_shape()
            shape.fill.background()
        shape.shadow.inherit = False
        shape.line.color.rgb = _hex(LINE)
        shape.line.width = Pt(1.1)
        if head:
            etree.SubElement(shape.line._get_or_add_ln(), qn('a:tailEnd')).set('type', 'triangle')

    def note(self, x, y, s, rot=0):
        self.text(x, y, s, NOTE_PT, ha='center', va='center', rot=rot, italic=True, backed=True)


def legend(d, y):
    intro = lines_of(INTRO, INTRO_PT, W - 0.1, True)
    d.text(0.02, y, '\n'.join(intro), INTRO_PT, True)
    y += len(intro) * lh(INTRO_PT) + 0.07
    x = 0.02
    d.text(x, y + 0.085, 'Tag colour:', LEGEND_PT, True, va='center')
    x += width_of('Tag colour:', LEGEND_PT, True) + 0.1
    for key in 'IRBDPTX':
        fill, _, name = STEP[key]
        d.rect(x, y + 0.02, 0.13, 0.13, fill, LINE, 0.6, rounded=False)
        d.text(x + 0.16, y + 0.085, name, LEGEND_PT, va='center')
        x += 0.16 + width_of(name, LEGEND_PT) * 1.06 + 0.07
    return y + 0.17


def layout(d):
    """Place the whole diagram on canvas d. Returns the y it ends at."""
    y = legend(d, 0.0)

    # 1. power on
    y += 0.1
    b1 = d.card(0.3, y, 7.3, '1. POWER ON',
                ['Name every port once (config.hpp). Load saved tuning from the SD card (TUNE.CFG). '
                 'Start the background jobs. Draw the brain screen.'], ['G-89', 'G-70', 'G-41'])
    # 2. which mode
    cx = W / 2
    dy = b1 + 0.13
    d.path([(cx, b1), (cx, dy)])
    dh = 0.52
    d.diamond(cx, dy, 3.6, dh, '2. Which mode is the field\ncontroller asking for?')
    d.note(cx + 2.95, dy + 0.1, 'asked again every time\nthe mode changes')
    top = dy + dh + 0.15

    ax_, aw = 0.0, 2.05
    bx, bw = 2.2, 2.9
    cx_, cw = 5.25, 2.65
    d.path([(cx - 1.8, dy + dh / 2), (ax_ + aw / 2, dy + dh / 2), (ax_ + aw / 2, top)])
    d.path([(cx, dy + dh), (cx, top)])
    d.path([(cx + 1.8, dy + dh / 2), (cx_ + cw / 2, dy + dh / 2), (cx_ + cw / 2, top)])

    # 3a. disabled
    y = d.header(ax_, top, aw, 'DISABLED: get ready') + 0.09
    y = d.card(ax_, y, aw, 'Pick the autonomous routine',
               ["On the brain screen's Auton tab, tap the routine for this match. The choice is saved on the SD card."],
               ['G-40', 'G-41', 'G-96']) + 0.09
    y = d.card(ax_, y, aw, 'Check the robot',
               ['Diag tab: is every motor and sensor plugged in? Home tab: battery and SD card.'],
               ['G-41', 'G-43']) + 0.09
    a_end = d.card(ax_, y, aw, 'After a rebuild: calibrate, then Auto-Tune',
                   ['The robot spins in place to measure where its sensors sit. Short test drives measure the motors, '
                    'and the gains are calculated, not guessed.'], ['G-30', 'G-49', 'G-51', 'G-53'])

    # 3b. autonomous
    m = 0.2                                     # side margins the loop-back arrows run in
    y = d.header(bx, top, bw, 'AUTONOMOUS: run the chosen routine') + 0.09
    r_top = y
    r_end = d.card(bx + m, y, bw - 2 * m, 'Routine: short steps, run in order',
                   ['drive(24), turnTo(90), moveToPoint(x, y), or a planned trajectory. The lift and claw can move '
                    'while the robot drives.'], ['G-93', 'G-95', 'G-91'])
    s_top = r_end + 0.13
    d.path([(bx + bw / 2, r_end), (bx + bw / 2, s_top)])
    s_end = d.card(bx + m, s_top, bw - 2 * m, 'One step, repeated every 10 ms',
                   ['1. Where is the robot? (Odometry, below)', '2. PID: how many volts close the gap?',
                    '3. Mixer: split the volts over six wheels.'], ['G-32', 'G-12', 'G-14', 'G-16', 'G-20'])
    q_top = s_end + 0.13
    d.path([(bx + bw / 2, s_end), (bx + bw / 2, q_top)])
    qh, qw = 0.52, 1.9
    d.diamond(bx + bw / 2, q_top, qw, qh, 'Is this step\nfinished?')
    qm = q_top + qh / 2
    lx, rx = bx + 0.08, bx + bw - 0.08
    d.path([(bx + bw / 2 - qw / 2, qm), (lx, qm), (lx, (r_top + r_end) / 2), (bx + m, (r_top + r_end) / 2)])
    d.note(lx, (qm + r_end) / 2 + 0.1, 'Yes, within 1 in and 2\u00b0: next step', rot=90)
    d.path([(bx + bw / 2 + qw / 2, qm), (rx, qm), (rx, (s_top + s_end) / 2), (bx + bw - m, (s_top + s_end) / 2)])
    d.note(rx, (qm + s_end) / 2 + 0.03, 'Not yet', rot=90)
    x_top = q_top + qh + 0.26
    d.path([(bx + bw / 2, q_top + qh), (bx + bw / 2, x_top)])
    d.note(bx + bw / 2, q_top + qh + 0.115, 'Out of time, or the mode changed')
    b_end = d.card(bx + m, x_top, bw - 2 * m, 'Stop and say why',
                   ['The step reports it, so the routine can end instead of driving on blind.'], ['G-96', 'G-39'])

    # 3c. driver control
    y = d.header(cx_, top, cw, 'DRIVER CONTROL: repeat all match') + 0.09
    cwi = cw - m
    c1_top = y
    c1_end = d.card(cx_, y, cwi, 'Drive from the sticks',
                    ["Ignore stick jitter and apply the driver's curve. Turn the stick by the robot's heading, so "
                     'forward is always away from the driver. Hold that heading if bumped. The mixer sends volts '
                     'to six wheels.'], ['G-22', 'G-63', 'G-20', 'G-59'])
    c2_top = c1_end + 0.13
    d.path([(cx_ + cwi / 2, c1_end), (cx_ + cwi / 2, c2_top)])
    c2_end = d.card(cx_, c2_top, cwi, 'Buttons (macros)',
                    ['Read every button once, then walk one priority list: the first rule that applies wins and sets '
                     'the lift, claw and pistons. autoClaw shuts the claw when its sensor sees a Pin arrive.'],
                    ['G-64', 'G-66', 'G-101'])
    k_top = c2_end + 0.13
    d.path([(cx_ + cwi / 2, c2_end), (cx_ + cwi / 2, k_top)])
    kh, kw = 0.52, 1.9
    d.diamond(cx_ + cwi / 2, k_top, kw, kh, 'Auto-cycle\nbutton pressed?')
    km = k_top + kh / 2
    c3_top = k_top + kh + 0.25
    d.path([(cx_ + cwi / 2, k_top + kh), (cx_ + cwi / 2, c3_top)])
    d.note(cx_ + cwi / 2, k_top + kh + 0.11, 'Yes')
    c_end = d.card(cx_, c3_top, cwi, 'Robot shuttles loader to goal by itself',
                   ['It reuses the autonomous steps. Touching a drive stick cancels it at once.'], ['G-97'])
    ex = cx_ + cw - 0.07
    d.path([(cx_ + cwi, (c3_top + c_end) / 2), (ex, (c3_top + c_end) / 2), (ex, (c1_top + c1_end) / 2),
            (cx_ + cwi, (c1_top + c1_end) / 2)])
    d.path([(cx_ + cwi / 2 + kw / 2, km), (ex, km)], head=False)
    d.note(cx_ + cwi / 2 + kw / 2 + 0.13, km - 0.1, 'No')
    d.note(ex, (c1_end + k_top) / 2, 'next loop', rot=90)

    # always running in the background, in every mode (the upper grey bar)
    band_top = max(a_end, b_end, c_end) + 0.13
    widths = [1.92, 2.84, 1.2, 1.58]
    gap = (W - 0.16 - sum(widths)) / 3
    xs = [0.08]
    for w_ in widths[:-1]:
        xs.append(xs[-1] + w_ + gap)
    d.text(0.1, band_top + 0.06, 'ALWAYS RUNNING IN THE BACKGROUND, IN ALL THREE MODES', TITLE_PT, True)
    ky = band_top + 0.27
    ends = [
        d.card(xs[0], ky, widths[0], 'Odometry (every 10 ms)',
               ['Tracking wheels and the inertial sensor add up every small movement into x, y and heading. '
                'Every step above reads its position here.'], ['G-25', 'G-27', 'G-29', 'G-30']),
        d.card(xs[1], ky, widths[1], 'Position check (20 times a second)',
               ['Four distance sensors are compared with a map of the field. Do 2 or more agree on one spot? Yes: ease '
                'odometry toward it. No: change nothing. Off in match routines until it is reliable on the robot.'],
               ['G-72', 'G-74', 'G-76', 'G-81', 'G-85', 'G-103']),
        d.card(xs[2], ky, widths[2], 'Heat watch',
               ['Corner motor hot and weak? The center wheels add the missing push.'], ['G-61']),
        d.card(xs[3], ky, widths[3], 'Logger',
               ['Every PID step, position and motor goes to memory, then the SD card. Memory full? Drop the row, '
                'count it: never slow the robot.'], ['G-68', 'G-70']),
    ]
    band_end = max(ends) + 0.08
    d.rect(0, band_top, W, band_end - band_top, BAND, '#999999', 0.8, rounded=False, back=True)
    d.path([(xs[1], ky + 0.45), (xs[0] + widths[0], ky + 0.45)])

    # off the robot, on a laptop (the lower grey bar)
    lap_top = band_end + 0.2
    lw_ = [2.3, 2.3, 2.6]
    lgap = (W - 0.16 - sum(lw_)) / 2
    lx_ = [0.08, 0.08 + lw_[0] + lgap, 0.08 + lw_[0] + lw_[1] + 2 * lgap]
    d.text(0.1, lap_top + 0.06, 'OFF THE ROBOT, ON A LAPTOP: how the code is checked and improved', TITLE_PT, True)
    ly = lap_top + 0.27
    lends = [
        d.card(lx_[0], ly, lw_[0], 'Desktop tests',
               ['48 test files check the math against answers worked out by hand. They run on every code change.'],
               ['G-23', 'G-66']),
        d.card(lx_[1], ly, lw_[1], 'Simulator',
               ['Drives the same routine, with the same step names, on a drawn field before the robot is free.'],
               ['G-79', 'G-81', 'G-96']),
        d.card(lx_[2], ly, lw_[2], 'Log visualizer',
               ['Replays a match from the SD card, lists what went wrong, proposes better gains and writes TUNE.CFG, '
                'which step 1 loads.'], ['G-70', 'G-97']),
    ]
    lap_end = max(lends) + 0.08
    d.rect(0, lap_top, W, lap_end - lap_top, BAND, '#999999', 0.8, rounded=False, back=True)
    sx = xs[3] + widths[3] - 0.45
    d.path([(sx, ends[3]), (sx, ly)])
    d.note(sx - 0.42, (band_end + lap_top) / 2, 'SD card')
    return lap_end


def picture():
    """The matplotlib copy of the diagram, for the preview only."""
    d = Plot(12)
    h = layout(d) + 0.02
    plt.close(d.fig)
    d = Plot(h)
    layout(d)
    path = os.path.join(nb.IMG, 'code_summary.png')
    d.fig.savefig(path, dpi=300, facecolor='white')
    plt.close(d.fig)
    return path, h


def write_pptx(out):
    prs = Presentation(os.path.join(HERE, 'template.pptx'))
    slide = prs.slides.add_slide(next(l for l in prs.slide_layouts if l.name == 'ONE_COLUMN_TEXT'))
    for ph in list(slide.placeholders):  # no footer on this page: no title, name, date or page number
        ph._element.getparent().remove(ph._element)
    layout(Slide(slide))
    _, tf = nb._textbox(slide, 0.30, 9.95, 7.90, 0.34)
    nb._fill_text(tf, CITATIONS, 9)
    prs.save(out)
    return len(slide.shapes)


def write_preview(out, picture_path, h):
    s = nb.S
    im = Image.new('RGB', (int(8.5 * s), 11 * s), '#FFFFFF')
    d = ImageDraw.Draw(im)
    with Image.open(picture_path) as pic:
        im.paste(pic.convert('RGB').resize((int(W * s), int(h * s)), Image.LANCZOS), (int(OX * s), int(OY * s)))
    nb._draw_text(d, CITATIONS, 0.35, 9.97, 9, 7.8)
    im.save(out)


def main():
    path, h = picture()
    root = os.path.join(HERE, '..')
    count = write_pptx(os.path.join(root, 'Code_Summary.pptx'))
    write_preview(os.path.join(root, 'Code_Summary.png'), path, h)
    print('diagram %.2f in tall, room for %.2f; %d shapes on the slide' % (h, ROOM, count))
    if h > ROOM:
        print('OVER: the diagram runs into the citations line')


if __name__ == '__main__':
    main()
