"""Guard the actual compiled solids used by the assembly fixtures."""
from examples.assembly import geometry


def test_compiled_gear_and_journal_geometry(tmp_path):
    result = geometry.run(tmp_path)
    failed = [name for name, check in result['checks'].items() if not check['passed']]
    assert result['passed'], failed
