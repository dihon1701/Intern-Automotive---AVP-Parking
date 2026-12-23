"""Structured error data for AVP planning."""

from dataclasses import dataclass

from .enums import ErrorScope, PlanningErrorCode


@dataclass(frozen=True, slots=True)
class PlanningError:
    """Immutable error information produced by planning modules.

    This model describes an error without deciding how the
    planning pipeline should recover from it.

    Error-code and scope combinations are interpreted by the
    module, result and mission lifecycle contracts.
    """

    code: PlanningErrorCode
    scope: ErrorScope
    message: str
    module_name: str | None = None
    candidate_id: str | None = None

    def __post_init__(self) -> None:
        """Validate the approved structured error contract."""

        if not isinstance(self.code, PlanningErrorCode):
            raise TypeError(
                "code must be a PlanningErrorCode"
            )

        if not isinstance(self.scope, ErrorScope):
            raise TypeError(
                "scope must be an ErrorScope"
            )

        if self.code is PlanningErrorCode.NONE:
            raise ValueError(
                "PlanningError cannot use error code NONE"
            )

        if not isinstance(self.message, str):
            raise TypeError(
                "message must be a string"
            )

        if not self.message.strip():
            raise ValueError(
                "message must not be empty or whitespace-only"
            )

        for field_name in ("module_name", "candidate_id"):
            value = getattr(self, field_name)

            if value is None:
                continue

            if not isinstance(value, str):
                raise TypeError(
                    f"{field_name} must be a string or None"
                )

            if not value.strip():
                raise ValueError(
                    f"{field_name} must not be empty "
                    "or whitespace-only"
                )
