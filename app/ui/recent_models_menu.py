"""Windows-style side submenu for successfully imported models."""
import os
from collections import Counter

from PySide6.QtCore import QSettings
from PySide6.QtWidgets import QMenu

from app.recent_models import (
    PIN_LIMIT,
    clean_paths,
    ordered_paths,
    path_status,
    remember,
    toggle_pin,
)

_PREFIX = 'recent_models/v1/'

# Match MainWindow._MENUBAR_STYLE. These popup menus do not necessarily
# inherit the menu bar stylesheet when parented to the main window.
_MENU_STYLE = (
    'QMenu{background:#ffffff;color:#1f1f1f;font-size:12px;'
    'font-family:"Segoe UI",Arial;border:1px solid #b0b0b0;border-radius:0px;}'
    'QMenu::item{padding:5px 24px 5px 12px;border-radius:0px;'
    'background:transparent;color:#1f1f1f;}'
    'QMenu::item:selected:enabled{background:#0078d4;color:#ffffff;}'
    'QMenu::item:disabled{background:transparent;color:#737373;}'
    'QMenu::separator{height:1px;background:#d0d0d0;margin:2px 0;}'
)



class RecentModelsMenu(QMenu):
    def __init__(self, parent, open_model, settings=None):
        super().__init__('Recent Models', parent)
        self.setObjectName('recentModelsMenu')
        self.setStyleSheet(_MENU_STYLE)
        self.setToolTipsVisible(True)
        self._open_model = open_model
        self._settings = settings
        self.aboutToShow.connect(self.refresh)

    def _store(self):
        if self._settings is None:
            self._settings = QSettings('SmartGrid', 'SmartGrid')
        return self._settings

    def _read(self):
        store = self._store()
        pins = clean_paths(store.value(_PREFIX + 'pinned', []))[:PIN_LIMIT]
        return ordered_paths(store.value(_PREFIX + 'paths', []), pins), pins

    def _write(self, paths, pins):
        store = self._store()
        store.setValue(_PREFIX + 'paths', ordered_paths(paths, pins))
        store.setValue(_PREFIX + 'pinned', clean_paths(pins)[:PIN_LIMIT])
        store.sync()

    def record(self, path):
        paths, pins = self._read()
        self._write(remember(paths, pins, path), pins)

    def clear_history(self):
        self._write([], [])

    def remove_missing(self):
        paths, pins = self._read()
        self._write([p for p in paths if path_status(p) != 'missing'],
                    [p for p in pins if path_status(p) != 'missing'])

    def _toggle_pin(self, path):
        paths, pins = self._read()
        self._write(paths, toggle_pin(pins, path))

    def _open_if_present(self, path):
        if path_status(path) == 'available':
            self._open_model(path)
        else:
            self.refresh()

    @staticmethod
    def _label(path, counts):
        name = os.path.basename(path)
        if counts[os.path.normcase(name)] > 1:
            name += ' — ' + os.path.dirname(path)
        # Qt treats ampersands as keyboard mnemonics.
        return name.replace('&', '&&')

    def refresh(self):
        self.clear()
        paths, pins = self._read()
        pin_keys = {os.path.normcase(p) for p in pins}
        counts = Counter(os.path.normcase(os.path.basename(p)) for p in paths)
        missing = False
        for path in paths:
            pinned = os.path.normcase(path) in pin_keys
            status = path_status(path)
            exists = status == 'available'
            missing |= status == 'missing'
            label = ('★ ' if pinned else '') + self._label(path, counts)
            action = self.addAction(label + ('' if exists else f' ({status})'))
            action.setToolTip(path)
            action.setStatusTip(path)
            action.setEnabled(exists)
            action.triggered.connect(lambda checked=False, p=path: self._open_if_present(p))
        if not paths:
            self.addAction('No recent models').setEnabled(False)
        self.addSeparator()
        pin_menu = self.addMenu('Pin / unpin model')
        pin_menu.setStyleSheet(_MENU_STYLE)
        pin_menu.setToolTipsVisible(True)
        pin_menu.setEnabled(bool(paths))
        for path in paths:
            pinned = os.path.normcase(path) in pin_keys
            action = pin_menu.addAction(('Unpin ' if pinned else 'Pin ') + self._label(path, counts))
            action.setToolTip(path)
            action.setEnabled(pinned or len(pins) < PIN_LIMIT)
            action.triggered.connect(lambda checked=False, p=path: self._toggle_pin(p))
        action = self.addAction('Remove missing entries', self.remove_missing)
        action.setEnabled(missing)
        action = self.addAction('Clear History', self.clear_history)
        action.setEnabled(bool(paths))
