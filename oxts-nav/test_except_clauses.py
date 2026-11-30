"""ftplib.all_errors is a tuple (and already includes OSError). Nesting it
inside another except tuple - `except (OSError, ftplib.all_errors)` -
makes Python 3.11 raise TypeError the moment any exception reaches that
handler, so the error it was meant to catch crashes the caller instead.
Found live 2026-11-29: oxts-nav's startup config download died this way
when the xNAV wasn't reachable, and the same pattern was in seven other
handlers. This test reads the source rather than importing app.py, which
starts the service's threads."""

import ast
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent


def nested_all_errors(tree):
    for node in ast.walk(tree):
        if isinstance(node, ast.ExceptHandler) and isinstance(node.type, ast.Tuple):
            for elt in node.type.elts:
                if isinstance(elt, ast.Attribute) and elt.attr == "all_errors":
                    yield node.lineno


class ExceptClauseTest(unittest.TestCase):
    def test_all_errors_is_never_nested_in_an_except_tuple(self):
        found = []
        for path in sorted(HERE.glob("*.py")):
            for line in nested_all_errors(ast.parse(path.read_text())):
                found.append(f"{path.name}:{line}")
        self.assertEqual(found, [], "use `except ftplib.all_errors` or `except (*ftplib.all_errors, X)`")

    def test_the_fixed_forms_catch_what_they_should(self):
        import ftplib

        for exc in (OSError(113, "No route to host"), ftplib.error_perm("550"), EOFError()):
            try:
                raise exc
            except ftplib.all_errors:
                pass
        try:
            raise ValueError("bad name")
        except (*ftplib.all_errors, ValueError):
            pass


if __name__ == "__main__":
    unittest.main()
