import math


class ValidationError(ValueError):
    """Raised when pipeline data validation fails."""


def require(condition, message):
    if not condition:
        raise ValidationError(message)


def require_dict(value, name):
    require(
        isinstance(value, dict),
        f"{name} must be an object",
    )
    return value


def require_list(value, name):
    require(
        isinstance(value, list),
        f"{name} must be a list",
    )
    return value


def require_fields(data, fields, name="object"):
    require_dict(data, name)

    missing = [
        field for field in fields
        if field not in data
    ]

    require(
        not missing,
        f"{name} missing required fields: {missing}",
    )


def require_finite_number(value, name, positive=False):
    require(
        type(value) in (int, float)
        and math.isfinite(value),
        f"{name} must be a finite number",
    )

    if positive:
        require(
            value > 0,
            f"{name} must be positive",
        )

    return value
