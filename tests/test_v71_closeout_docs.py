"""Static checks for the V7.1 closeout, without importing Qt."""
import ast
import re
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]


def test_closeout_links_and_modes():
    for name in ('README.md', 'docs/USER_GUIDE.md', 'docs/TECHNICAL_REFERENCE.md'):
        text = (ROOT / name).read_text(encoding='utf-8')
        assert 'ALGORITHM_REFERENCE.md' in text
    ref = (ROOT / 'docs/ALGORITHM_REFERENCE.md').read_text(encoding='utf-8')
    for mode in ('Boundary Box', 'Adaptive', 'Conform', 'Mesh Flow'):
        assert mode in ref
    assert 'preview-only' in ref
    assert 'V7.1.3 R6' in (ROOT / 'docs/RELEASE_HISTORY.md').read_text(encoding='utf-8')


def test_closeout_help():
    tree = ast.parse((ROOT / 'app/main_window.py').read_text(encoding='utf-8'))
    methods = {n.name: ' '.join(x.value for x in ast.walk(n) if isinstance(x, ast.Constant) and isinstance(x.value, str))
               for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    assert 'SmartGrid' in methods['_show_about']
    assert 'Full Pack ZIP' in methods['_show_about']
    assert 'connector-only' in methods['_show_view_settings_help']
    assert 'Full Pack' in methods['_show_help']
    assert 'bounded' in methods['_show_path_modes_guide']
    assert 'nearest-12' in methods['_show_formulas']
    assert 'nozzle' in methods['_show_robot_settings_help'].lower()


def test_closeout_standard_interface_contract():
    source = (ROOT / 'app/main_window.py').read_text(encoding='utf-8')
    help_text = source[source.index('    def _show_help(self)'):source.index('    def _export_json(self)')]
    for text in (help_text, (ROOT / 'README.md').read_text(encoding='utf-8')):
        assert not re.search(r'\bV\d+(?:\.\d+)+\b', text, re.I)
        assert 'comparison' not in text.lower()
        assert 'Improved Adaptive' not in text
        assert 'Improved Conform' not in text
    assert 'Show Coverage' in help_text and 'preview-only' in help_text
