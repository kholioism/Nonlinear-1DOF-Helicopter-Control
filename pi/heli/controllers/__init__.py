from .base import Controller, ControllerInput, Reference
from .manual import Manual
from .pid import PID
from .smc import SMC
from .sta import SuperTwistingSMC

REGISTRY = {c.NAME: c for c in (SMC, SuperTwistingSMC, PID, Manual)}

__all__ = ["Controller", "ControllerInput", "Reference", "REGISTRY", "SMC", "SuperTwistingSMC", "PID", "Manual"]
