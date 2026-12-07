"""Packaging: the installed data, entry points and path lookup."""
import ast
from pathlib import Path

import pytest

from beast_mujoco.paths import package_share

ROOT = Path(__file__).resolve().parents[1]


def test_package_share_finds_siblings():
    assert package_share('beast_description').joinpath('package.xml').is_file()
    assert package_share('beast_bringup').joinpath('config/hardware.yaml').is_file()


def test_share_override(monkeypatch, tmp_path):
    monkeypatch.setenv('BEAST_DESCRIPTION_SHARE', str(tmp_path))
    assert package_share('beast_description') == tmp_path.resolve()
    monkeypatch.setenv('BEAST_DESCRIPTION_SHARE', str(tmp_path / 'missing'))
    with pytest.raises(FileNotFoundError):
        package_share('beast_description')


def test_unknown_package_is_reported(monkeypatch):
    with pytest.raises(FileNotFoundError, match='NO_SUCH_PKG_SHARE'):
        package_share('no_such_pkg')


def test_entry_points_exist():
    tree = ast.parse((ROOT / 'setup.py').read_text())
    points = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant)
              and isinstance(n.value, str) and ' = beast_mujoco.' in n.value]
    assert points
    for point in points:
        module, function = point.split(' = ')[1].split(':')
        assert (ROOT / (module.replace('.', '/') + '.py')).is_file()
        assert f'def {function}(' in (ROOT / (module.replace('.', '/') + '.py')).read_text()


def test_requirements_pin_mujoco():
    assert 'mujoco==3.13.0' in (ROOT / 'requirements.txt').read_text()
