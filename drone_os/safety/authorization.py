"""Authorization scopes and policy for flight commands.

Nothing in SS Drone OS may bypass the SafetyKernel, and the kernel may not
bypass this policy.  Hardware backends start in a disarmed, non-flight state:
arming and takeoff require an explicit operator authorization *and* a
deliberately confirmed hardware configuration.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..core.models import Authorization, AuthorizationScope, CommandKind


def operator_authorization(
    principal: str, now_s: float, ttl_s: float = 60.0, token: str | None = None
) -> Authorization:
    return Authorization(
        scope=AuthorizationScope.OPERATOR,
        principal=principal,
        token=token,
        issued_at_s=now_s,
        expires_at_s=now_s + ttl_s,
    )


def autonomy_authorization(now_s: float, ttl_s: float = 5.0, principal: str = "mission-controller") -> Authorization:
    return Authorization(
        scope=AuthorizationScope.MISSION_AUTONOMY,
        principal=principal,
        issued_at_s=now_s,
        expires_at_s=now_s + ttl_s,
    )


def emergency_authorization(now_s: float, ttl_s: float = 5.0, principal: str = "safety-kernel") -> Authorization:
    return Authorization(
        scope=AuthorizationScope.EMERGENCY,
        principal=principal,
        issued_at_s=now_s,
        expires_at_s=now_s + ttl_s,
    )


_FLIGHT_COMMANDS = frozenset(
    {CommandKind.GOTO, CommandKind.TAKEOFF, CommandKind.ARM}
)
_EMERGENCY_COMMANDS = frozenset({CommandKind.HOLD, CommandKind.RTL, CommandKind.LAND})


@dataclass(frozen=True)
class AuthorizationPolicy:
    """Decides which authorization scopes may authorize which command kinds."""

    autonomy_enabled: bool = True
    allow_autonomous_arming: bool = False
    hardware_backend: bool = False
    hardware_confirmed: bool = False

    def allowed(self, kind: CommandKind, scope: AuthorizationScope) -> bool:
        if scope == AuthorizationScope.NONE:
            return False

        # Real hardware: flight-changing commands need explicit operator
        # authorization and a confirmed hardware configuration.
        if self.hardware_backend:
            if not self.hardware_confirmed and kind in _FLIGHT_COMMANDS:
                return False
            if kind in (CommandKind.ARM, CommandKind.TAKEOFF):
                return scope == AuthorizationScope.OPERATOR
            if scope == AuthorizationScope.OPERATOR:
                return True
            if scope == AuthorizationScope.EMERGENCY:
                return kind in _EMERGENCY_COMMANDS
            return self.autonomy_enabled and kind in (CommandKind.GOTO, CommandKind.HOLD)

        if scope == AuthorizationScope.OPERATOR:
            return True
        if scope == AuthorizationScope.EMERGENCY:
            return kind in _EMERGENCY_COMMANDS
        if scope == AuthorizationScope.MISSION_AUTONOMY:
            if kind == CommandKind.ARM:
                return self.autonomy_enabled and self.allow_autonomous_arming
            if kind == CommandKind.TAKEOFF:
                return self.autonomy_enabled and self.allow_autonomous_arming
            return self.autonomy_enabled
        return False
