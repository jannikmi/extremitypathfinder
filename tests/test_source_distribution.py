"""The source distribution contains the files its tests need (``source-include`` in ``pyproject.toml``)"""

import re
import tomllib
from pathlib import Path

ROOT = Path(__file__).parent.parent
SCRIPT_IMPORT = re.compile(
    r"^\s*from scripts(?:\.(\w+) import| import (\w+))", re.MULTILINE
)


def included_files() -> set[str]:
    config = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    patterns = config["tool"]["uv"]["build-backend"]["source-include"]
    return {
        path.relative_to(ROOT).as_posix()
        for pattern in patterns
        for path in ROOT.glob(pattern)
    }


def test_scripts_imported_by_the_tests_are_included():
    imported = {
        f"scripts/{module or name}.py"
        for path in (ROOT / "tests").glob("*.py")
        for module, name in SCRIPT_IMPORT.findall(path.read_text(encoding="utf-8"))
    }
    assert imported, "no imports found"
    assert imported <= included_files()


def test_documentation_pages_are_included():
    """the tests run the examples of the pages and check the contributing guide"""
    docs = ROOT / "docs"
    pages = [*docs.glob("*.rst"), *docs.glob("contributing/*.md")]
    assert pages, "no pages found"
    assert {page.relative_to(ROOT).as_posix() for page in pages} <= included_files()
