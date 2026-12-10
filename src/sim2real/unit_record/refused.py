"""The one error this package raises when it will not do what was asked with a record."""

from __future__ import annotations


class RecordRefused(ValueError):
    """A record was refused: it would overwrite a different dated file, it is for another description, or it is not a record."""
