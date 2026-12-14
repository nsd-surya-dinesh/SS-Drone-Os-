"""SS Drone OS - a single-controller disaster-response drone operating system.

The package is organised around one authoritative controller:

    operator interface -> SwarmController -> mission/swarm/mesh/safety -> HAL -> fleet

All backends (pure simulation, ArduPilot SITL, PX4 SITL, future hardware) share
the same mission logic.  The only backend-specific code lives under
:mod:`drone_os.hal`.
"""

__version__ = "0.3.0rc1"
