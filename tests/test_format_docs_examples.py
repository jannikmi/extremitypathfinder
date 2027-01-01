"""The code blocks of reStructuredText files are found and replaced (``scripts/format_docs_examples.py``)

ruff is no test dependency: the tests use a stand-in for it.
"""

import pytest

from scripts.format_docs_examples import format_examples

SOURCE = """\
Title
=====

.. code-block:: python
    :caption: unformatted

    first
      nested

    last


* a list

  .. code:: py

     item

.. code-block:: console

    first

text with first
"""
FORMATTED = """\
Title
=====

.. code-block:: python
    :caption: unformatted

    FIRST
      NESTED

    LAST


* a list

  .. code:: py

     ITEM

.. code-block:: console

    first

text with first
"""


def test_only_python_blocks_are_formatted():
    assert format_examples(SOURCE, str.upper) == FORMATTED


def test_formatter_receives_dedented_code():
    received = []

    def unchanged(code: str) -> str:
        received.append(code)
        return code

    assert format_examples(SOURCE, unchanged) == SOURCE
    assert received == ["first\n  nested\n\nlast\n", "item\n"]


@pytest.mark.parametrize(
    "source",
    [
        "",
        "no block\n",
        ".. code-block:: python",
        ".. code-block:: python\n\ntext\n",
        ".. code-block:: python\n\n    code",
    ],
)
def test_edge_cases_are_kept(source):
    assert format_examples(source, lambda code: code) == source


def test_number_of_lines_may_change():
    source = ".. code-block:: python\n\n    a; b\n\ntext\n"
    expected = ".. code-block:: python\n\n    a\n\n    b\n\ntext\n"
    assert format_examples(source, lambda code: "a\n\nb\n") == expected


def test_error_names_the_line():
    def fail(code: str) -> str:
        raise ValueError("invalid syntax")

    with pytest.raises(ValueError, match="line 8: invalid syntax"):
        format_examples(SOURCE.replace("    first\n", "\n    first\n", 1), fail)
