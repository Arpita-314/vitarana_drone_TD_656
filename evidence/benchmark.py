"""Seeded synthetic benchmark; no real-world performance claims."""
import random
import json
from engine import verify

def run(seed=42, n=2000):
    rng=random.Random(seed)
    stats={k:{"valid":0,"invalid":0} for k in ("pass","fail","inconclusive")}
    baseline={k:{"valid":0,"invalid":0} for k in ("pass","fail")}
    for _ in range(n):
        bias=rng.uniform(-5,5)
        sigma=rng.uniform(.05,1.2)
        coverage=rng.uniform(.85,1)
        reference=50+rng.gauss(0,.1)
        measurement=50+bias+rng.gauss(0,sigma)
        truth="valid" if abs(bias)<=2 and coverage>=.95 else "invalid"
        obs=dict(measurement=measurement,reference=reference,measurement_sigma=sigma,reference_sigma=.1,coverage=coverage)
        stats[verify(obs)["decision"]][truth]+=1
        baseline["pass" if abs(measurement-reference)<=2 else "fail"][truth]+=1
    return dict(seed=seed,n=n,synthetic=True,engine=stats,point_estimate_baseline=baseline)

if __name__=="__main__":
    print(json.dumps(run(),indent=2))
