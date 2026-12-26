import pytest

from modular_uav import sims
from modular_uav.batch.physics import ready


def pytest_configure(config):
    """Compile the physics once, before the workers of pytest-xdist start."""
    if not hasattr(config, "workerinput"):
        ready()


@pytest.fixture(autouse=True)
def engine_installed(request):
    """Skip a test that flies an engine (its parameter sim, backend or engine) that is not installed here."""
    case = getattr(request.node, "callspec", None)
    for name in ("sim", "backend", "engine"):
        engine = case.params.get(name) if case else None
        if engine and sims.missing(engine):
            pytest.skip(sims.missing(engine))
