"""Preview.6C R1 regression: completed report refresh and readable table."""
from pathlib import Path


def _sources():
    root=Path(__file__).resolve().parents[1]
    return (root/'app/main_window.py').read_text(encoding='utf-8'),(root/'app/ui/algorithm_compare_dialog.py').read_text(encoding='utf-8')


def test_comparison_report_refreshes_finalized_time():
    main,_=_sources()
    start=main.index('    def _coverage_report(self):')
    end=main.index("        if 'reference_area' in r:",start)
    fragment=main[start:end]
    assert 'self._remember_algorithm_coverage(r)' in fragment
    assert fragment.index('self._remember_algorithm_coverage(r)') > fragment.index('if r is None:')


def test_comparison_report_refresh_does_not_regenerate_path():
    main,_=_sources()
    fragment=main[main.index('    def _coverage_report(self):'):main.index("        if 'reference_area' in r:",main.index('    def _coverage_report(self):'))]
    assert 'self._on_generate(' not in fragment
    assert '_clear_paths(' not in fragment


def test_explicit_table_color_and_selection_contrast():
    _,gui=_sources()
    for part in ('QTableWidget{background:#ffffff;color:#202936',
                 'QHeaderView::section{background:#dce6f1;color:#152435',
                 'selection-background-color:#1765b3;selection-color:#ffffff',
                 'setAlternatingRowColors(True)'):
        assert part in gui


def test_table_item_foreground_and_report_notes_legible():
    _,gui=_sources()
    assert "label_item.setForeground(QColor('#202936'))" in gui
    assert "item.setForeground(QColor('#202936'))" in gui
    assert "warnings.setStyleSheet('color:#7d4d09; background:#fff8e9;" in gui
