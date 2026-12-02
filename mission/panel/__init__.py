"""
mission/panel - the control panel (task T5b, SPEC 12).

A small web page served by the mission program (Python's built-in http.server only).
It SHOWS the mission (map, drones, radio links, reports, clock) and CHANGES radio
settings; its Start and Recall buttons go to the GCS agent, which sends everything
through the radio like any other command.

Honest autonomy (CLAUDE.md rule 12): no agent module may import this package, and
nothing the panel shows is passed to any agent. A test checks the imports.
"""
