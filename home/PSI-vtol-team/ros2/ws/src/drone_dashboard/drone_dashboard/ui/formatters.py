from __future__ import annotations


def fmt_float(value: float | None, digits: int = 2, suffix: str = "") -> str:
    if value is None:
        return "--"
    return f"{value:.{digits}f}{suffix}"


def fmt_bool(value: bool) -> str:
    return "YES" if value else "NO"


def fmt_time(seconds: float | None) -> str:
    if seconds is None:
        return "00:00"
    total = max(0, int(seconds))
    minutes, secs = divmod(total, 60)
    hours, minutes = divmod(minutes, 60)
    if hours:
        return f"{hours:02d}:{minutes:02d}:{secs:02d}"
    return f"{minutes:02d}:{secs:02d}"
