"""Static regression checks for the standard application's active dispatch and help."""
import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_standard_dispatch_uses_refined_generators_and_automatic_waypoints():
    source = (ROOT / 'app/main_window.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    methods = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    for method, generator in (('_generate_face_grid_flat', 'generate_improved_adaptive_route'),
                              ('_generate_face_grid_mesh', 'generate_improved_conform_route')):
        body = ast.unparse(methods[method])
        assert generator in body
        assert 'wpt_mm = 0.0' in body
        assert '_fg_gen.generate_conform_route' not in body
        assert '_fg_gen.generate_adaptive_grid_route' not in body
    assert '_comparison_original' not in source
    assert '_change_comparison' not in source


def test_standard_help_has_no_release_or_temporary_comparison_instructions():
    import re
    source = (ROOT / 'app/main_window.py').read_text(encoding='utf-8')
    help_text = source[source.index('    def _show_help(self)'):source.index('    def _export_json(self)')]
    readme = (ROOT / 'README.md').read_text(encoding='utf-8')
    for text in (help_text, readme):
        assert not re.search(r'\bV\d+(?:\.\d+)+\b', text, re.I)
        assert 'comparison' not in text.lower()
        assert 'Improved Adaptive' not in text
        assert 'Improved Conform' not in text
    assert 'Show Coverage' in help_text
    assert 'preview-only' in help_text


def test_final_menu_locations_and_coverage_width():
    source = (ROOT / 'app/main_window.py').read_text(encoding='utf-8')
    ribbon = (ROOT / 'app/ui/ribbon.py').read_text(encoding='utf-8')
    tree = ast.parse(source)
    methods = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    menus = ast.unparse(methods['_build_menus'])
    assert "file_menu.addAction('View Settings...', self._open_view_settings)\n    file_menu.addAction('Exit', self.close)" in menus
    assert "help_menu.addAction('Coverage Report...', self._coverage_report)" in menus
    assert "mb.addMenu('View')" not in menus
    assert '_set_coverage_width' not in source and 'self._coverage_width' not in source
    assert 'coverage_width_btn' not in ribbon and 'coverage_report_btn' not in ribbon
    assert 'self._build_coverage()' not in ribbon
    assert 'pitch, standoff' in ast.unparse(methods['_ensure_coverage'])
