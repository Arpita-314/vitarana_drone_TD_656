"""Correlated normal-error model with bounded residual systematic bias."""
import math

def interval(measurement, reference, measurement_sigma, reference_sigma, correlation=0., bias_bound=0.):
    vals=(measurement,reference,measurement_sigma,reference_sigma,correlation,bias_bound)
    if not all(map(math.isfinite,vals)) or min(measurement_sigma,reference_sigma)<=0 or not -1<=correlation<=1 or bias_bound<0:
        raise ValueError("invalid uncertainty model")
    # Equivalent to var(m-r), written to avoid cancellation near rho=1.
    u=math.hypot(measurement_sigma-reference_sigma,math.sqrt(2*(1-correlation))*math.sqrt(measurement_sigma)*math.sqrt(reference_sigma))
    d=measurement-reference
    margin=1.959963984540054*u+bias_bound
    lo,hi=d-margin,d+margin
    if not all(map(math.isfinite,(lo,hi))): raise ValueError("numeric overflow")
    return lo,hi

def screen(measurement,reference,measurement_sigma,reference_sigma,tolerance,correlation=0.,bias_bound=0.):
    if not math.isfinite(tolerance) or tolerance<=0: raise ValueError("invalid tolerance")
    lo,hi=interval(measurement,reference,measurement_sigma,reference_sigma,correlation,bias_bound)
    decision="pass" if lo>=-tolerance and hi<=tolerance else "fail" if lo>tolerance or hi< -tolerance else "inconclusive"
    return dict(decision=decision,interval=[lo,hi],correlation=correlation,bias_bound=bias_bound)
