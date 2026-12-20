"""Single-stroke font for R A M Z G H. Coordinates in a unit box: x 0..1 (left->right), y 0..1 (bottom->top).
Each letter = list of strokes; each stroke = list of (x, y). Pen lifts between strokes."""
import numpy as np

def _arc(cx, cy, rx, ry, a0, a1, n=10):
    t = np.radians(np.linspace(a0, a1, n))
    return [(cx + rx*np.cos(k), cy + ry*np.sin(k)) for k in t]

FONT = {
 "R": [[(0,0),(0,1)] + _arc(0.5,0.75,0.5,0.25,90,-90) + [(0,0.5)],
       [(0.45,0.5),(1,0)]],
 "A": [[(0,0),(0.5,1),(1,0)], [(0.2,0.4),(0.8,0.4)]],
 "M": [[(0,0),(0,1),(0.5,0.35),(1,1),(1,0)]],
 "Z": [[(0,1),(1,1),(0,0),(1,0)]],
 "G": [_arc(0.5,0.5,0.5,0.5,40,320,16) + [(1,0.45),(0.55,0.45)]],
 "H": [[(0,0),(0,1)], [(1,0),(1,1)], [(0,0.5),(1,0.5)]],
}

def text_strokes(text, origin_xy, h, w, gap):
    """returns list of strokes in the PAPER plane, as (x, y) in metres of the BASE frame.
    Text runs along +Y (left->right when you look from the robot toward the paper), letters grow along +X."""
    strokes = []
    ox, oy = origin_xy
    for i, ch in enumerate(text.upper()):
        y0 = oy + i*(w + gap)
        for st in FONT[ch]:
            strokes.append([(ox + v*h, y0 + u*w) for (u, v) in st])
    return strokes
