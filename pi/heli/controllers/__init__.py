from .base import Controller, ControllerInput, Reference
from .manual import Manual
from .pid import PID
from .smc import SMC

REGISTRY = {c.NAME: c for c in (SMC, PID, Manual)}

__all__ = ["Controller", "ControllerInput", "Reference", "REGISTRY", "SMC", "PID", "Manual"]
