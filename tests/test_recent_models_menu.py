import os

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
import pytest
from PySide6.QtCore import QSettings
from PySide6.QtWidgets import QApplication

from app.ui.recent_models_menu import RecentModelsMenu


@pytest.fixture
def settings(tmp_path):
    app = QApplication.instance() or QApplication([])
    yield QSettings(str(tmp_path/'history.ini'), QSettings.Format.IniFormat)


def test_menu_reopens_saved_path_and_preserves_other_settings(settings, tmp_path):
    path = tmp_path/'a&b.stl'
    path.touch()
    settings.setValue('stl_export/v2/path_diameter', 4)
    opened = []
    menu = RecentModelsMenu(None, opened.append, settings)
    menu.record(str(path))
    other = RecentModelsMenu(None, opened.append, settings)
    other.refresh()
    action = other.actions()[0]
    assert action.text() == 'a&&b.stl'
    assert action.toolTip() == str(path)
    action.trigger()
    assert opened == [str(path)]
    other.clear_history()
    assert path.exists()
    assert other._read() == ([], [])
    assert int(settings.value('stl_export/v2/path_diameter')) == 4


def test_missing_entries_and_pinning(settings, tmp_path):
    a, b = [tmp_path/n for n in ('a.stl', 'b.obj')]
    a.touch(); b.touch()
    menu = RecentModelsMenu(None, lambda p: None, settings)
    menu.record(str(a)); menu.record(str(b)); menu._toggle_pin(str(a))
    menu.refresh()
    assert menu.actions()[0].text().startswith('★ ')
    a.unlink()
    menu.refresh()
    assert not menu.actions()[0].isEnabled()
    menu.remove_missing()
    assert menu._read() == ([str(b)], [])


def test_recent_and_pin_submenus_have_explicit_readable_style(settings, tmp_path):
    path = tmp_path/'example.stl'
    path.touch()
    menu = RecentModelsMenu(None, lambda p: None, settings)
    menu.record(str(path))
    for _ in range(2):
        menu.refresh()
        pin_menu = next(a.menu() for a in menu.actions() if a.menu() is not None)
        for popup in (menu, pin_menu):
            style = popup.styleSheet()
            assert 'background:#ffffff;color:#1f1f1f' in style
            assert 'QMenu::item:selected:enabled{background:#0078d4;color:#ffffff;}' in style
            assert 'QMenu::item:disabled{background:transparent;color:#737373;}' in style
