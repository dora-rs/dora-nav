"""The p99 budget of a LiDAR tick (test_sensor_render_offline.py): the design's 30 ms. NAV_TEST_P99_BUDGET_MS sets another
for an explicit diagnostic run on a slower host (Xavier measured 30.0-33.8 ms). The run prints the budget it used, warns
when it is not the design's, and conftest.py names every budget used at the end of the run, so no run passes on a
relaxed budget silently."""
import math
import os
import warnings

DESIGN_MS=30
USED={}          # budget in ms: where it came from, for the run summary


def p99_budget_s():
    """The budget in seconds; ValueError when NAV_TEST_P99_BUDGET_MS is set but not a positive number."""
    raw=os.environ.get('NAV_TEST_P99_BUDGET_MS')
    if raw is None:
        print('p99 budget %d ms (the design budget)'%DESIGN_MS)
        USED[DESIGN_MS]='the design budget'
        return DESIGN_MS/1000
    try:ms=float(raw)
    except ValueError:ms=math.nan
    if not (math.isfinite(ms) and ms>0):raise ValueError('NAV_TEST_P99_BUDGET_MS=%r: give the budget in milliseconds, a positive number'%raw)
    print('p99 budget %g ms (NAV_TEST_P99_BUDGET_MS)'%ms)
    if ms==DESIGN_MS:USED[ms]='NAV_TEST_P99_BUDGET_MS, the design budget'
    else:
        USED[ms]='NAV_TEST_P99_BUDGET_MS, not the design %d ms'%DESIGN_MS
        warnings.warn('NAV_TEST_P99_BUDGET_MS=%s: p99 budget %g ms, not the design %d ms'%(raw,ms,DESIGN_MS),UserWarning)
    return ms/1000


def summary_lines():
    return ['LiDAR tick p99 budget used: %g ms (%s)'%(ms,why) for ms,why in sorted(USED.items())]
