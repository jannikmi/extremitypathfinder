"""Format the Python code blocks of reStructuredText files with ruff.

usage:
    python scripts/format_docs_examples.py docs/1_usage.rst [...]    # rewrites the files, exit code 1 if any changed

``ruff format`` itself formats Python files (including the examples in docstrings) and the code blocks
of Markdown files, but does not support reStructuredText. Requires ``ruff`` (installed by the pre-commit hook),
which is configured in ``pyproject.toml``.
"""

import argparse
import re
import subprocess
import sys
import textwrap
from collections.abc import Callable
from pathlib import Path

DIRECTIVE = re.compile(
    r"^(?P<indent> *)\.\. (?:code-block|code|sourcecode):: (?:python3?|py) *$"
)
OPTION = re.compile(r"^ *:[\w-]+:")


def _indentation(line: str) -> int:
    return len(line) - len(line.lstrip(" "))


def _code_range(lines: list[str], directive_idx: int) -> tuple[int, int]:
    """the lines [start, end) of the code of a directive, without its options and the surrounding blank lines"""
    indent = _indentation(lines[directive_idx])
    start = directive_idx + 1
    while start < len(lines) and OPTION.match(lines[start]):
        start += 1
    end = start
    while end < len(lines) and (
        not lines[end].strip() or _indentation(lines[end]) > indent
    ):
        end += 1
    while start < end and not lines[start].strip():
        start += 1
    while end > start and not lines[end - 1].strip():
        end -= 1
    return start, end


def format_examples(source: str, format_code: Callable[[str], str]) -> str:
    """the reStructuredText with all its Python code blocks formatted, everything else unchanged

    :raises ValueError: when a block cannot be formatted, naming its line
    """
    lines = source.split("\n")
    formatted: list[str] = []
    idx = 0
    while idx < len(lines):
        if not DIRECTIVE.match(lines[idx]):
            formatted.append(lines[idx])
            idx += 1
            continue
        start, end = _code_range(lines, idx)
        formatted += lines[idx:start]
        if start < end:
            block = lines[start:end]
            prefix = " " * min(_indentation(line) for line in block if line.strip())
            code = textwrap.dedent("\n".join(block)) + "\n"
            try:
                code = format_code(code)
            except ValueError as error:
                raise ValueError(f"code block in line {start + 1}: {error}") from error
            formatted += textwrap.indent(code.rstrip("\n"), prefix).split("\n")
        idx = end
    return "\n".join(formatted)


def ruff_format(code: str) -> str:
    result = subprocess.run(
        ["ruff", "format", "--stdin-filename", "example.py", "-"],
        input=code,
        capture_output=True,
        encoding="utf-8",
        check=False,
    )
    if result.returncode != 0:
        raise ValueError(result.stderr.strip())
    return result.stdout


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("files", nargs="*", type=Path)
    exit_code = 0
    for path in parser.parse_args(argv).files:
        source = path.read_text(encoding="utf-8")
        try:
            formatted = format_examples(source, ruff_format)
        except ValueError as error:
            print(f"{path}: {error}", file=sys.stderr)
            exit_code = 1
            continue
        if formatted != source:
            path.write_text(formatted, encoding="utf-8")
            print(f"formatted {path}")
            exit_code = 1
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
