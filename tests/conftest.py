"""Explicit calibration for reproducing pre-installation experimental records."""

import pytest


@pytest.fixture
def archived_inertias(monkeypatch):
    """Recreate the body's archived XML and names, never change the calibration check.

    Only the arm-only learning study used this interface. Current simulator,
    adaptive requests, and forecast workers always default to the installation.
    """
    from ambac.twin.condition import assemble
    from ambac.twin.control.adaptive import body
    from ambac.twin.control.learning import bank
    from ambac.twin.installed import LAYOUT

    def reference(vehicle, **options):
        craft = assemble(vehicle + "_nominal" if vehicle in LAYOUT else vehicle, **options)
        craft.name = vehicle
        return craft

    monkeypatch.setattr(body, "assemble", reference)
    for cache in (body._calibration, bank.profile):
        cache.cache_clear()
    try:
        yield
    finally:
        for cache in (body._calibration, bank.profile):
            cache.cache_clear()
