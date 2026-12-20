"""Build a freestanding, header-only C99 distribution from the control declarations.

The portable preprocessing and source pairing happen on the maintainer's PC.
Nothing in the resulting include graph refers to the original C library, compiler
profile or host. Data acquisition uses its own transport-independent adapter.
"""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import re
import subprocess

from api_docs import LANG, Contracts, Parser, block, caption, read

ROOT = Path(__file__).resolve().parents[3]
CTL = ROOT / "ctl/component"
FLOAT = ROOT / "ctl/component_f"
MATH = "detail/control_math.h"
MANUAL = {"dsa/dsa_dl_scope.h", "intrinsic/discrete/fir_filter.h"}
# These two functions were individually guarded in the original C headers.
SHARED = {"ctl_calc_pos_err_4param", "ctl_rc_calc_min_capacity"}
NUMBER = re.compile(r"(?<![\w.])(?:\d+\.\d*|\.\d+|\d+(?=[eE]))(?:[eE][+-]?\d+)?(?!\w)")
MATH_FUN = re.compile(
    r"\b(sin|cos|tan|asin|acos|atan2?|sqrt|fabs|hypot|floor|ceil|exp|log|pow|fmod|round|fmax|fmin)\s*\("
)
WORD = re.compile(r"\b[A-Za-z_]\w*\b")
OPERATOR = {"add": "+", "sub": "-", "mul": "*", "div": "/"}
SCALAR = re.compile(r"\bscalar_(add|sub|mul|div)\(")


def arithmetic(text):
    """Expand the prelude's binary calls, preserving grouping of nested expressions."""
    while match := SCALAR.search(text):
        level, comma = 1, None
        for k in range(match.end(), len(text)):
            char = text[k]
            if char == "(":
                level += 1
            elif char == ")":
                level -= 1
                if not level:
                    break
            elif char == "," and level == 1:
                comma = k
        if level != 0 or comma is None:
            raise ValueError("Unbalanced scalar expression: " + text[match.start() : match.start() + 72])
        left, right = text[match.end() : comma], text[comma + 1 : k]
        # ctl_mul and friends convert the left operand before doing arithmetic.
        # Keep this cast for integers and division independent of usual promotions.
        text = text[: match.start()] + f"((float){left} {OPERATOR[match[1]]} {right})" + text[k + 1 :]
    return text


def floating(text):
    """Select C99 float math at every step, including constants and initialization."""
    text = re.sub(r"\b(?:double|float32_t)\b", "float", text)
    text = re.sub(r"\bva_arg\((\w+), float\)", r"va_arg(\1, double)", text)
    text = NUMBER.sub(r"\g<0>f", text)
    text = MATH_FUN.sub(r"\1f(", text)
    text = arithmetic(text)
    text = re.sub(r"\(\(ctrl_gt\)\(\(float\)\(([-+]?[\d.eE+-]+f)\)\)\)", r"\1", text)
    text = re.sub(r"\((?:ctrl_gt|parameter_gt|real_gt)\)", "(float)", text)
    return text


def numeric_c(text):
    """Preserve string and character literals, including diagnostic messages."""
    chunks = re.split(r"""("(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*')""", text)
    chunks[::2] = [floating(s) for s in chunks[::2]]
    return "".join(chunks)


def constants(source):
    """Expose public integer masks and formula macros which disappear during preprocessing."""
    pattern = r"(?m)^[ \t]*#define\s+((?:MTR_PROT_|SINV_PROT_BIT_|NPC_IDX_PHASE_|PMSM_ID_ENCODER_|MOTOR_PARAM_CALCULATE_)\w+)\b([^\n]+)"
    for key, value in re.findall(pattern, read(source)):
        expression, _, comment = value.partition("//")
        comment = comment.strip("!< \t.") or key.replace("_", " ").lower().capitalize()
        yield f"/** @brief {comment}. */\n#define {key}{numeric_c(expression.rstrip())}"


FLOAT_TYPES = {"float", "ctrl_gt", "parameter_gt", "real_gt"}
ATOMS = {"number_literal", "identifier", "call_expression", "field_expression", "subscript_expression"}


def float_fields(units):
    """Collect fields declared with a single, unambiguous floating type across all units."""

    scalar, other = set(), set()
    parser = Parser(LANG)

    def fields(node):
        if node.type == "field_declaration":
            typename = node.child_by_field_name("type")
            for field in node.children_by_field_name("declarator"):
                simple = field.type == "field_identifier"
                target = scalar if simple and typename and typename.text.decode() in FLOAT_TYPES else other
                while field and field.type != "field_identifier":
                    field = field.child_by_field_name("declarator")
                if field:
                    target.add(field.text)
        for child in node.named_children:
            fields(child)

    for unit in units.values():
        for kind, code in unit.blocks:
            if kind == "type":
                fields(parser.parse(code.encode()).root_node)
    return scalar - other


def simplify(text, fields):
    """Strip macro scaffolding without reassociating a sum or changing integer division."""

    if "(" not in text:
        return text
    data = text.encode()
    root = Parser(LANG).parse(data).root_node
    if root.has_error:
        return text
    floats = set()
    other = set()
    changes = []

    def visit(node):
        kind = node.type
        if kind in {"parameter_declaration", "declaration"}:
            typename = node.child_by_field_name("type")
            for item in node.children_by_field_name("declarator"):
                if item.type == "init_declarator":
                    item = item.child_by_field_name("declarator")
                if item and item.type == "identifier" and typename:
                    names = floats if typename.text.decode() in FLOAT_TYPES else other
                    names.add(item.text)
        if kind == "identifier":
            return kind, node.text in floats and node.text not in other
        if kind == "field_expression":
            return kind, node.child_by_field_name("field").text in fields
        if kind == "number_literal":
            return kind, node.text.endswith((b"f", b"F")) and b"x" not in node.text.lower()
        children = [visit(c) for c in node.named_children]
        if kind == "parenthesized_expression" and children:
            inner, scalar = children[0]
            # In conditionals the outermost parentheses are mandatory.
            parent = node.parent.type
            if (
                parent == "parenthesized_expression"
                or parent in {"assignment_expression", "init_declarator", "return_statement", "argument_list"}
                and inner != "comma_expression"
                or parent in {"cast_expression", "binary_expression", "unary_expression"}
                and inner in ATOMS
            ):
                changes.extend([(node.start_byte, node.start_byte + 1), (node.end_byte - 1, node.end_byte)])
                return inner, scalar
            return kind, scalar
        if kind == "cast_expression" and node.child_by_field_name("type").text.decode() in FLOAT_TYPES:
            if children[-1][1]:
                operand = node.child_by_field_name("value")
                # Preserve a pair of brackets around non-atomic operands.
                if children[-1][0] in ATOMS | {"cast_expression", "parenthesized_expression"}:
                    changes.append((node.start_byte, operand.start_byte))
                    return children[-1]
            return kind, True
        if kind == "binary_expression" and node.child_by_field_name("operator").text in (
            b"+",
            b"-",
            b"*",
            b"/",
        ):
            return kind, any(t[1] for t in children)
        if kind == "unary_expression" and node.child_by_field_name("operator").text in (b"+", b"-"):
            return kind, children[-1][1]
        if kind == "call_expression":
            function = node.child_by_field_name("function").text.decode()
            return kind, function.endswith("f") and bool(MATH_FUN.fullmatch(function[:-1] + "("))
        return kind, False

    visit(root)
    for i, j in sorted(changes, reverse=True):
        data = data[:i] + data[j:]
    return data.decode()


def standalone_files(units, formatter, jobs, banner):
    """Return the generated C headers. Heap-free storage and transport adapters are maintained separately."""

    fields = float_fields(units)
    owners = {}
    for name, unit in units.items():
        for symbol in unit.types | unit.symbols:
            owners.setdefault(symbol, name)

    def render(item):
        name, unit = item
        destination = FLOAT / name
        root = ROOT / "ctl/math_block"
        if name == MATH:
            docs = Contracts(
                [
                    h
                    for group in ("complex_lite", "vector_lite", "coordinate", "utilities", "matrix_lite")
                    for h in sorted((root / group).glob("*.h"))
                ]
            )
            title = "Float arithmetic, vectors, coordinates and memory views."
            original = "ctl/math_block"
        else:
            docs = Contracts([*[CTL / s for s in sorted(unit.sources)], CTL / name])
            title = caption(CTL / name)
            original = "ctl/component/" + name
        definitions, methods, prototypes = [], [], []
        symbols = set()
        used = set()
        for kind, raw in unit.blocks:
            text = numeric_c(raw)
            if kind == "function":
                # A removed cast can leave nested parentheses at the assignment site.
                simplified = simplify(text, fields)
                text = simplify(simplified, fields) if simplified != text else text
            if kind == "variable":
                text = text.removeprefix("inline ")
            if kind == "prototype":
                text = re.sub(r"^static ", "extern ", text)
            symbols.update(WORD.findall(text))
            rendered = docs.render(kind, text).replace(
                "A matching application specialization is required before use.",
                "The application must supply this function before use.",
            )
            if "typedef float real_gt;" in text:
                rendered = rendered.replace("Double-precision intermediate", "Single-precision intermediate")
            if kind == "function":
                signature = text.split("{", 1)[0].strip()
                key = re.search(r"\b(\w+)\s*\(", signature)[1]
                if key in used:
                    prototypes.append(signature + ";")
                if key in SHARED:
                    guard = "COMPONENT_F_" + key.upper() + "_DEFINED"
                    rendered = f"#ifndef {guard}\n#define {guard}\n{rendered}\n#endif"
                used.update(WORD.findall(text))
                methods.append(rendered)
            else:
                definitions.append(rendered)

        dependencies = {owners[s] for s in symbols & owners.keys() if s not in unit.types | unit.symbols}
        dependencies.discard(name)
        if name == MATH:
            dependencies.add("config.h")
        else:
            dependencies.add(MATH)
        includes = []
        for path in sorted(dependencies):
            rel = Path(os.path.relpath(FLOAT / path, destination.parent)).as_posix()
            includes.append(f'#include "{rel}"')
        preamble = banner
        if name == "dsa/ti_dlog/dlog_4ch_f.h":
            preamble = read(CTL / name).split("/**", 1)[0] + preamble
        description = block(
            f"@file {destination.name}\n@brief {title}\n@details Standalone float C implementation derived from {original}."
        )
        sections = [preamble + description, "#pragma once\n" + "\n".join(includes)]
        if name != MATH:
            sections.extend(constants(CTL / name))
        sections.extend(definitions)
        if prototypes:
            sections.append("\n".join(prototypes))
        sections.extend(methods)
        data = "\n\n".join(sections) + "\n"
        result = subprocess.run(
            [formatter, "--style=file", "--assume-filename=" + str(destination)],
            cwd=ROOT,
            input=data.encode("utf-8"),
            capture_output=True,
            check=True,
        )
        formatted = result.stdout.decode("utf-8").replace("\r\n", "\n")

        # Restore indentation of nested Doxygen comments after clang-format.
        def indent(match):
            return match[1] + match[2].replace("\n", "\n" + match[1])

        return destination, re.sub(r"(?m)^( +)(/\*\*\n(?: \*[^/\n][^\n]*\n| \*\n)* \*/)", indent, formatted)

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        return dict(pool.map(render, ((n, u) for n, u in units.items() if n not in MANUAL)))
