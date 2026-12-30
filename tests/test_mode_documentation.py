from pathlib import Path
import ast

ROOT = Path(__file__).resolve().parents[1]

def test_mode_guide_assets_and_help():
    guide = (ROOT / "docs/USER_GUIDE.md").read_text(encoding="utf-8")
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    source = (ROOT / "app/main_window.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "_show_path_modes_guide")
    text = " ".join(n.value for n in ast.walk(method) if isinstance(n, ast.Constant) and isinstance(n.value, str))
    for mode in ("Boundary Box", "Adaptive", "Conform", "Mesh Flow"):
        assert mode in guide and mode in readme and mode in text
        filename = mode.lower().replace(" ", "-") + ".svg"
        assert (ROOT / "docs/images" / filename).is_file()
        assert "images/" + filename in guide
        assert "docs/images/" + filename in readme
    assert "Algorithms & Planning..." in source
    assert "Compare Algorithms..." in source
    assert "preview-only" in text
    assert "Full Pack ZIP" in readme
    assert "preview-only" in readme
