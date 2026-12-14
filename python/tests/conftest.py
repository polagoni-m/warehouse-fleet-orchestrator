import pytest

from wfo import core


@pytest.fixture(scope="session")
def warehouse():
    return core.make_warehouse(core.WarehouseParams())


@pytest.fixture
def open_grid():
    return core.Grid.from_strings(["......", "......", "......", "......"])
