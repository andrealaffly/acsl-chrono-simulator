###############################################################################
# Copyright (c) 2025 Giri M. Kumar, Andrea L'Afflitto. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors
#    may be used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
###############################################################################
#
###############################################################################
# File:        gains_format.py
# Authors:     Giri M. Kumar
# Date:        December 2, 2026
# For info:    Andrea L'Afflitto
#              a.lafflitto@vt.edu
#
# Description:
#     The one formatter for gains_<CTRL>.json files, shared by the GA
#     (gains_codec.dumps) and the GUI gains editor (Save), so every gains
#     file written by a program looks like one written by hand:
#
#       "Gamma_x_translational": {
#         "scaling_coef": 0.5,
#         "matrix": [
#           [0.05,  0.0,    0.0,   0.0],
#           [ 0.0,  0.1,    0.0,   0.0],
#           [ 0.0,  0.0, 0.0625,   0.0],
#           [ 0.0,  0.0,    0.0, 0.025]
#         ]
#       },
#       "B_filter_mu": {
#         "scaling_coef": 1.0,
#         "matrix": [[1], [0]]
#       },
#
#     RULES
#       - a matrix (2+ rows and 2+ columns of numbers) is one row per line,
#         every column right-aligned to its widest number
#       - a vector (flat list, one row, or one column) is one line
#       - a section holding only plain values ("ROBUSTIFICATION", "HORIZON")
#         has its values lined up in one column
#       - numbers are written exactly, in their shortest form (1.0 stays
#         1.0, 1e-6 is written 1e-06); ints stay ints, bools true/false
#       - two-space indent, keys in their original order, trailing newline
#
#     LOSSLESS
#     Formatting never changes a value: hand-entered coefficients such as an
#     observer's -22107.676 must survive a GUI Save untouched. Rounding the
#     long numbers the optimizer produces is the GA's job (gains_codec.py
#     rounds each tuned value with round_sig before it reaches this file).
#
#     The output is plain JSON (nlohmann reads it in C++), and a pure
#     function of the data: the GA compares each run's copy of the gains file
#     byte for byte with what it wrote, so this must stay deterministic.
#
#     COMMAND LINE
#       python3 -m ga.gains_format FILE...          reformat files in place
#       python3 -m ga.gains_format --check FILE...  list the files that would
#                                                   change (exit 1 if any)
###############################################################################

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

SIGNIFICANT_DIGITS = 6   # what round_sig keeps (used by the GA for tuned values)
INDENT = "  "


# =============================================================================
# Numbers
# =============================================================================
def _is_number(value: Any) -> bool:
    """True for an int or float (a bool is a switch, not a number)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def round_sig(value: float, digits: int = SIGNIFICANT_DIGITS) -> float:
    """`value` rounded to `digits` significant digits (0 and non-finite values unchanged).
    format_number never calls this; the GA uses it on the values it tunes."""
    if not math.isfinite(value) or value == 0.0:
        return value
    return float(f"{value:.{digits}g}")


def format_number(value: Any) -> str:
    """One value as JSON text. A float is written in the shortest form that
    reads back as exactly the same float, so nothing is lost."""
    if isinstance(value, float) and not math.isfinite(value):
        raise ValueError(f"gains can't hold a non-finite number ({value!r}): it isn't valid JSON")
    return json.dumps(value)


# =============================================================================
# Lists
# =============================================================================
def _number_rows(value: Any) -> list[list[Any]] | None:
    """The rows of a non-empty, rectangular list of lists of numbers; None for anything else."""
    if not (isinstance(value, list) and value and all(isinstance(row, list) and row for row in value)):
        return None
    if any(len(row) != len(value[0]) or not all(_is_number(item) for item in row) for row in value):
        return None
    return value


def _inline_list(value: list) -> str:
    """A list on one line: [1.0, 2.0] or [[1], [0]]."""
    return "[" + ", ".join(_inline_list(item) if isinstance(item, list) else format_number(item) for item in value) + "]"


def _is_inline(value: Any) -> bool:
    """True for a list that goes on one line: empty, numbers only, or a one-row / one-column matrix."""
    if not isinstance(value, list):
        return False
    if all(_is_number(item) for item in value):
        return True
    rows = _number_rows(value)
    return rows is not None and (len(rows) == 1 or len(rows[0]) == 1)


def _format_list(value: list, depth: int) -> str:
    """A list at nesting `depth` (its opening bracket is already placed)."""
    if _is_inline(value):
        return _inline_list(value)
    pad, inner = INDENT * depth, INDENT * (depth + 1)
    rows = _number_rows(value)
    if rows is not None:
        # A matrix: one row per line, each column right-aligned to its widest number
        texts = [[format_number(item) for item in row] for row in rows]
        widths = [max(len(row[j]) for row in texts) for j in range(len(texts[0]))]
        lines = ["[" + ", ".join(text.rjust(width) for text, width in zip(row, widths)) + "]" for row in texts]
    else:
        # Anything else (lists of dicts, ragged lists): one item per line
        lines = [_format_value(item, depth + 1) for item in value]
    return "[\n" + ",\n".join(inner + line for line in lines) + f"\n{pad}]"


# =============================================================================
# Objects
# =============================================================================
def _format_dict(value: dict, depth: int) -> str:
    """An object at nesting `depth`. When every value is a plain value (a
    section like ROBUSTIFICATION), the values are lined up in one column."""
    if not value:
        return "{}"
    pad, inner = INDENT * depth, INDENT * (depth + 1)
    keys = [json.dumps(str(key)) + ":" for key in value]
    align = len(value) > 1 and not any(isinstance(item, (dict, list)) for item in value.values())
    width = max(len(key) for key in keys) if align else 0
    items = [f"{inner}{key.ljust(width)} {_format_value(item, depth + 1)}" for key, item in zip(keys, value.values())]
    return "{\n" + ",\n".join(items) + f"\n{pad}}}"


def _format_value(value: Any, depth: int) -> str:
    """Any JSON value at nesting `depth`."""
    if isinstance(value, dict):
        return _format_dict(value, depth)
    if isinstance(value, (list, tuple)):
        return _format_list(list(value), depth)
    return format_number(value)


def format_gains(data: Any) -> str:
    """The text of a gains file for `data`, ending in a newline."""
    return _format_value(data, 0) + "\n"


# =============================================================================
# Command line
# =============================================================================
def main(argv: list[str]) -> int:
    """Reformat gains files in place, or with --check only report which would change."""
    check = "--check" in argv
    paths = [Path(arg) for arg in argv if arg != "--check"]
    if not paths:
        print("usage: python3 -m ga.gains_format [--check] FILE...", file=sys.stderr)
        return 2
    changed = 0
    for path in paths:
        text = path.read_text(encoding="utf-8")
        formatted = format_gains(json.loads(text))
        if formatted == text:
            continue
        changed += 1
        print(f"{'would reformat' if check else 'reformatted'}: {path}")
        if not check:
            path.write_text(formatted, encoding="utf-8")
    return 1 if check and changed else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
