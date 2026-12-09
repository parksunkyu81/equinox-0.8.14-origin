def clip(x, lo, hi):
  return max(lo, min(hi, x))

def _interp1(xv, xp, fp, N):
  hi = 0
  while hi < N and xv > xp[hi]:
    hi += 1
  low = hi - 1
  return fp[-1] if hi == N and xv > xp[low] else (
    fp[0] if hi == 0 else
    (xv - xp[low]) * (fp[hi] - fp[low]) / (xp[hi] - xp[low]) + fp[low])

def interp(x, xp, fp):
  # Same arithmetic as before, without building a closure on every call.
  N = len(xp)
  if hasattr(x, '__iter__'):
    return [_interp1(v, xp, fp, N) for v in x]
  return _interp1(x, xp, fp, N)

def mean(x):
  return sum(x) / len(x)
