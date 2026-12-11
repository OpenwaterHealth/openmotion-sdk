"""Service Mode: a one-shot electrical and functional check of a whole unit.

``omotion.scripts.service_mode`` is the operator entry point. The checks are
in :mod:`omotion.service.checks`, the result model in
:mod:`omotion.service.model` and the report writers in
:mod:`omotion.service.report`. See ``docs/ServiceMode.md``.
"""

from .model import (  # noqa: F401
    FAIL,
    INFO,
    PASS,
    SKIP,
    WARN,
    Check,
    Section,
    ServiceReport,
    Unit,
)
