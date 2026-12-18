"""Offline measurement evidence screening; not a certification tool."""
import math

def verify(observation, tolerance=2.0, min_coverage=0.95):
    """Compare a reported measurement against an independent reference.
    Uncertainties are one-sigma, in the same units as the measurement.
    Independence and normality are assumptions, not inferred facts.
    """
    if not math.isfinite(tolerance) or tolerance <= 0 or not 0 < min_coverage <= 1:
        raise ValueError("invalid policy")
    required = ("measurement", "reference", "measurement_sigma", "reference_sigma", "coverage")
    try:
        if any(isinstance(observation[k], bool) for k in required):
            raise ValueError("boolean is not numeric")
        m, r, sm, sr, c = (float(observation[k]) for k in required)
        if not all(map(math.isfinite, (m,r,sm,sr,c))) or min(sm,sr) <= 0 or not 0 <= c <= 1:
            raise ValueError("invalid observation")
    except (KeyError, TypeError, ValueError, OverflowError):
        return {"decision":"inconclusive","reason":"missing or invalid evidence"}
    delta = m-r
    u = math.hypot(sm,sr)
    margin = 1.959963984540054*u
    if not all(map(math.isfinite,(delta,u,margin))):
        return {"decision":"inconclusive","reason":"numeric overflow"}
    lo, hi = delta-margin, delta+margin
    if not all(map(math.isfinite,(lo,hi))):
        return {"decision":"inconclusive","reason":"numeric overflow"}
    if c < min_coverage:
        decision, reason = "inconclusive", "insufficient coverage"
    elif lo >= -tolerance and hi <= tolerance:
        decision, reason = "pass", "interval within tolerance"
    elif lo > tolerance or hi < -tolerance:
        decision, reason = "fail", "interval outside tolerance"
    else:
        decision, reason = "inconclusive", "interval overlaps tolerance boundary"
    return dict(decision=decision,reason=reason,difference=delta,combined_sigma=u,interval=[lo,hi],coverage=c,tolerance=tolerance)
