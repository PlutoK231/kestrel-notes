"""
mission/conductor - task T10 (D70): the CONDUCTOR.

One live planner at the GCS owns every drone's future as a time-stamped 3D track and streams
each drone the next few seconds of its own track every second. Design: docs/plans/T10_CONDUCTOR.md.

    geometry.py   where things are: places, beside points, relay layout, hold fixes, pads, the V
    checks.py     the ONE check every grant and the whole-plan check use (R4)
    jobs.py       the strategic layer: which position is handed over when (design 4.0)
    grants.py     LIFT, HANDOVER, DESCENT, RECALL and R6's re-certification (design 4)
    core.py       the Conductor: committed tracks, the commit rule, tick(), the stream, the WATCH
"""
from mission.conductor.core import Conductor  # noqa: F401
