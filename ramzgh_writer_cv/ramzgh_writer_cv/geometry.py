"""Letter and test-shape stroke definitions in the paper frame. No kinematics here."""

# Unit box: x 0..1 left to right, y 0..1 bottom to top. Each letter is a list of strokes.
LETTERS = {
    'R': [[(0, 0), (0, 1), (.7, 1), (1, .85), (1, .65), (.7, .5), (0, .5)], [(.45, .5), (1, 0)]],
    'A': [[(0, 0), (0, 1), (1, 1), (1, 0)], [(0, .5), (1, .5)]],
    'M': [[(0, 0), (0, 1), (.5, .45), (1, 1), (1, 0)]],
    'Z': [[(0, 1), (1, 1), (0, 0), (1, 0)]],
    'G': [[(1, .8), (.7, 1), (.3, 1), (0, .75), (0, .25), (.3, 0), (.7, 0), (1, .25), (1, .5), (.55, .5)]],
    'H': [[(0, 0), (0, 1)], [(1, 0), (1, 1)], [(0, .5), (1, .5)]],
}
SHAPES = {
    'point': [[(0, 0), (0, 0)]],
    'hline': [[(0, 0), (1, 0)]],
    'vline': [[(0, 0), (0, 1)]],
    'square': [[(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]],
}


def strokes(text, w, h, gap):
    """Return [(letter_number, [(x, y), ...]), ...] in metres on the paper."""
    if text in SHAPES:
        return [(0, [(x * w, y * h) for x, y in s]) for s in SHAPES[text]]
    out = []
    for i, ch in enumerate(text.upper()):
        if ch not in LETTERS:
            raise ValueError(f'No shape for "{ch}"')
        out += [(i, [(i * (w + gap) + x * w, y * h) for x, y in s]) for s in LETTERS[ch]]
    return out



