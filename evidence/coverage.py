"""Independent geometric coverage of declared inspection cells.
Not proof of visibility, image quality, or physical asset identity.
"""
import math

def assess(expected, observations, min_quality=.8):
    if not math.isfinite(min_quality) or not 0<=min_quality<=1:
        raise ValueError("invalid quality threshold")
    expected=list(expected)
    if not expected or any(not isinstance(x,str) or not x for x in expected) or len(set(expected))!=len(expected):
        raise ValueError("expected cells must be unique nonempty strings")
    target=set(expected); seen=set()
    for cell,quality in observations:
        if not math.isfinite(quality) or not 0<=quality<=1:
            raise ValueError("invalid quality")
        if cell in target and quality>=min_quality: seen.add(cell)
    return dict(coverage=len(seen)/len(target),expected=len(target),observed=len(seen),missing=sorted(target-seen))
