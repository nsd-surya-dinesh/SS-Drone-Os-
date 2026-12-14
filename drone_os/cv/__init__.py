"""SS Drone OS Computer Vision subsystem.

Computer Vision is a first-class intelligence subsystem but is deliberately
separate from mission, safety and flight control. CV emits *events*; it never
issues flight commands and never bypasses the SafetyKernel.

Data-source provenance is explicit: ``SIMULATED``, ``RECORDED_VIDEO`` and
``PHYSICAL_CAMERA`` are never mixed. Detection accuracy is only reported when a
labelled evaluation dataset exists; otherwise model status is
``MODEL_NOT_VALIDATED``.
"""

__version__ = "0.3.0-dev"
