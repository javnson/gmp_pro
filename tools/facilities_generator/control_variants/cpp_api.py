"""Lower control formulas to C++ object methods and value arithmetic.

Inspect C syntax before qualifying dependent C++ names. In particular a pointer
is a receiver only when its pointee is an owned state in the same module.
Callbacks, variadic APIs and nullable service adapters remain free of this rule.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
import re

from tree_sitter import Parser
from api_docs import LANG, declarations, ident

DQ = "intrinsic/complex/dq_pi.h"
MATH = "detail/control_math.h"
NATIVE = {
    DQ: [MATH, "intrinsic/continuous/continuous_pid.h"],
    "intrinsic/discrete/fir_filter.h": [],
}
STATIC = {MATH, "dsa/dsa_dl_scope.h"}
BORROWED_AXES = {"digital_power/inv/inv_voltage_ctrl.h", "digital_power/inv/inv_neg_ctrl.h"}
OPS = {"scalar_add": "+", "scalar_sub": "-", "scalar_mul": "*", "scalar_div": "/"}
VECTOR = re.compile(r"ctl_vector([234])_(clear|copy|add|sub|scale|dot|mag_sq)$")
RECORD = re.compile(r"typedef struct\s*(\w*)\s*\{.*\}\s*(\w+)((?:\s*,\s*\w+)*)\s*;", re.S)
PARK = re.compile(r"ctl_ct_(i?)park(2?)(_neg)?$")
PREFIX = re.compile(r"\(ctl_vector2_t\s*\*\)\s*&(.*)$")
FIRST = re.compile(r"^(const\s+)?(\w+)\s*\*\s*(\w+)$")
SIMPLE = re.compile(r"^[\w.]+(?:(?:->|\.)\w+|\[[\w.]+\])*$")
CAST = re.compile(r"\b(?:ctrl_gt|parameter_gt|double)\b")


@dataclass(frozen=True)
class Method:
    """One verified first-argument receiver in a specific C declaration."""

    state: str
    receiver: str
    name: str
    const: bool


def short_name(state, name):
    """Keep the distinguishing part of a family of overloaded control operations."""
    base = state.removeprefix("ctl_").removesuffix("_t")
    op = name.removeprefix("ctl_")
    for prefix in (base, base.removesuffix("_ctrl"), base.removesuffix("_filter")):
        if re.search(rf"(^|_){prefix}(_|$)", op):
            op = re.sub(rf"(^|_){prefix}(_|$)", "_", op).strip("_")
            break
    return op or name


def methods_for(units):
    """Index receivers once, so that a parent controller calls its children's methods."""
    methods = {}
    calls = Counter()
    addresses = set()
    for path, unit in units.items():
        records = {}
        for kind, text in unit.blocks:
            m = RECORD.fullmatch(text)
            if kind == "type" and m:
                records[m[2]] = text
            if kind == "function":
                addresses.update(re.findall(r"\b(ctl_\w+)\b(?!\s*\()", text.split("{", 1)[-1]))
        if path in STATIC:
            continue
        for kind, text in unit.blocks:
            if kind != "function" or "..." in text:
                continue
            item = next(declarations(text), None)
            if not item or not item.args:
                continue
            first = FIRST.fullmatch(item.args[0][1])
            if not first or first[2] not in records:
                continue
            state, receiver = first[2], first[3]
            body = re.sub(r"\bassert\([^;]+;", "", text.split("{", 1)[1])
            if re.search(rf"!\s*{receiver}\b(?!\s*->)|\b{receiver}\s*[!=]=\s*(?:NULL|0)\b", body):
                continue
            name = short_name(state, item.name)
            if re.search(rf"\b{name}\b", records[state]) or name[0].isdigit():
                name = item.name.removeprefix("ctl_")
            methods[item.name] = Method(state, receiver, name, bool(first[1]))
            calls[state, name] += 1
    for api, method in list(methods.items()):
        if api in addresses:
            del methods[api]
        elif calls[method.state, method.name] > 1:
            methods[api] = Method(method.state, method.receiver, api.removeprefix("ctl_"), method.const)
    return methods


def value(ptr):
    """Dereference a C pointer argument, eliding an immediately preceding address-of."""
    if ptr.startswith("&"):
        return ptr[1:]
    return "*" + ptr if SIMPLE.fullmatch(ptr) else "*(" + ptr + ")"


def receiver(ptr):
    if ptr == "this":
        return "this->"
    if ptr.startswith("&"):
        return ptr[1:] + "."
    return (ptr if SIMPLE.fullmatch(ptr) else "(" + ptr + ")") + "->"


def expression(name, args, methods):
    """Return a value expression in the selected domain, or None for an ordinary call."""
    if name in OPS:
        # Raw encoder counts and their base are both integers. Convert before division.
        left = args[0]
        if name == "scalar_div" or re.fullmatch(r"[0-9]+[uUlL]*", left):
            left = f"CtlScalar({left})"
        return f"({left} {OPS[name]} {args[1]})"
    park = PARK.fullmatch(name)
    if park:
        sample, orientation, output = args
        phase = receiver(orientation) + "phasor()"
        if bool(park[1]) == bool(park[3]):
            phase += ".conj()"
        if prefix := PREFIX.fullmatch(sample):
            signal = prefix[1] + ".template head<2>()."
        elif sample in ("this->iab", "this->vab"):
            signal = "vector<CtlScalar, 2>{{" + sample + "[0]," + sample + "[1]}}."
        else:
            signal = receiver(sample)
        return f"{value(output)} = {signal}rotated({phase})"
    if name == "ctl_ct_clarke_2ph" and PREFIX.fullmatch(args[0]):
        src, dst = (PREFIX.fullmatch(arg)[1] for arg in args)
        return (
            f"{{ auto phases = {src}.template head<2>(); auto ab = phases;"
            f"ctl_ct_clarke_2ph(&phases, &ab); {dst}.set_head(ab); }}"
        )
    if name in ("ctl_vector2_sat_circle_sq", "ctl_vector2_sat_rect"):
        prefix = PREFIX.fullmatch(args[0])
        if prefix and args[0] != args[1]:
            raise ValueError("Expected in-place limiting of the d-q prefix")
        target = prefix[1] if prefix else value(args[0])
        src = target + ".template head<2>()." if prefix else receiver(args[1])
        method = (
            f"limited_squared({args[2]})"
            if name.endswith("_sq")
            else f"clamped({value(args[3])}, {value(args[2])})"
        )
        return f"{target}.set_head({src}{method})" if prefix else f"{target} = {src}{method}"
    match = VECTOR.fullmatch(name)
    if match:
        op = match[2]
        v = list(map(value, args))
        if op == "clear":
            return f"{v[0]} = {{}}"
        if op in ("copy", "add") and (prefix := PREFIX.fullmatch(args[0])):
            src = v[1] if op == "copy" else v[1] + " + " + v[2]
            return f"{prefix[1]}.set_head({src})"
        if op == "copy":
            if prefix := PREFIX.fullmatch(args[1]):
                return f"{v[0]} = {prefix[1]}.template head<2>()"
            return f"{v[0]} = {v[1]}"
        if op in ("add", "sub"):
            sign = "+" if op == "add" else "-"
            return f"{v[0]} = {v[1]} {sign} {v[2]}"
        if op == "scale":
            return f"{v[0]} = {v[1]} * {args[2]}"
        if op == "dot":
            return receiver(args[0]) + "dot(" + v[1] + ")"
        return receiver(args[0]) + "squared_norm()"
    if name in methods:
        obj = receiver(args[0])
        if name == "ctl_attach_voltage_inv" and (prefix := PREFIX.fullmatch(args[1])):
            return (
                obj
                + "vab = "
                + prefix[1]
                + ".dat; "
                + obj
                + "phasor = "
                + args[2]
                + "; "
                + obj
                + "idq_sink = "
                + args[3]
            )
        if name == "ctl_step_dq_pi":
            # FOC owns a full d-q-0 sample. Never alias its storage as a 2-vector.
            feedback = re.fullmatch(r"\(ctl_vector2_t\s*\*\)\s*&(.*)", args[2])
            if not feedback:
                raise ValueError("Check the newly added d-q feedback convention: " + str(args))
            return (
                value(args[4])
                + " = "
                + obj
                + "step("
                + value(args[1])
                + ", "
                + feedback[1]
                + ".template head<2>(), "
                + value(args[3])
                + ")"
            )
        if name == "ctl_set_dq_pi_rect_limit":
            return obj + "set_rect_limit(" + value(args[1]) + ", " + value(args[2]) + ")"
        return obj + methods[name].name + "(" + ", ".join(args[1:]) + ")"
    return None


def avoid_shadowing(text, fields):
    """Rename only bindings that hide data members when C code becomes a method.

    Resolve identifiers before rendering the C++ syntax. Fields, string literals,
    unrelated scopes and the receiver retain their original spelling. Contracts.render
    uses the revised signature to map the C parameter descriptions by position.
    """
    source = text.encode()
    function = Parser(LANG).parse(source).root_node.named_children[0]
    signature = function.child_by_field_name("declarator")
    while signature.type == "pointer_declarator":
        signature = signature.child_by_field_name("declarator")
    used = fields | set(re.findall(r"\b\w+\b", text))
    edits = []

    def bind(declarator, names, suffix):
        key = ident(declarator)
        if key in fields:
            candidate = key + suffix
            index = 2
            while candidate in used:
                candidate = key + suffix + str(index)
                index += 1
            used.add(candidate)
            names[key] = candidate

    def visit(node, names):
        if node.type in ("compound_statement", "for_statement"):
            names = names.copy()
        if node.type == "identifier":
            key = node.text.decode()
            if key in names:
                edits.append((node.start_byte, node.end_byte, names[key].encode()))
            return
        for i, child in enumerate(node.children):
            if node.type == "declaration" and node.field_name_for_child(i) == "declarator":
                bind(child, names, "_local")
            if child.is_named:
                visit(child, names)

    names = {}
    for arg in signature.child_by_field_name("parameters").named_children[1:]:
        bind(arg.child_by_field_name("declarator"), names, "_arg")
        visit(arg, names)
    visit(function.child_by_field_name("body"), names)
    for start, end, replacement in reversed(edits):
        source = source[:start] + replacement + source[end:]
    return source.decode()


def lower_body(text, methods, method):
    """Rewrite expression nodes only. Preserve grouping and the number of evaluations."""
    tree = Parser(LANG).parse(text.encode())
    body = tree.root_node.named_children[0].child_by_field_name("body")
    if body is None:
        raise ValueError(text[:100])
    source = text.encode()

    def render(node):
        if node.type == "identifier" and method and node.text.decode() == method.receiver:
            return "this"
        if node.type == "call_expression":
            name = node.child_by_field_name("function").text.decode()
            if (
                name in methods
                or name in OPS
                or VECTOR.fullmatch(name)
                or PARK.fullmatch(name)
                or name in ("ctl_ct_clarke_2ph", "ctl_vector2_sat_circle_sq", "ctl_vector2_sat_rect")
            ):
                args = []
                for arg in node.child_by_field_name("arguments").named_children:
                    while arg.type == "parenthesized_expression" and arg.named_child_count == 1:
                        arg = arg.named_children[0]
                    val = render(arg)
                    if name in OPS and arg.type in ("binary_expression", "conditional_expression"):
                        val = "(" + val + ")"
                    args.append(val)
                replacement = expression(name, args, methods)
                if replacement is not None:
                    return replacement
        if node.type == "cast_expression" and CAST.fullmatch(node.child_by_field_name("type").text.decode()):
            inner = node.child_by_field_name("value")
            while inner.type == "parenthesized_expression":
                inner = inner.named_children[0]
            val = render(inner)
            if inner.type == "cast_expression" and val.startswith("CtlScalar("):
                return val
            return "CtlScalar(" + val + ")"
        if node.type == "parenthesized_expression" and node.named_child_count == 1:
            inner = node.named_children[0]
            if inner.type == "cast_expression" and CAST.fullmatch(
                inner.child_by_field_name("type").text.decode()
            ):
                return render(inner)
        start = node.start_byte
        chunks = []
        for child in node.named_children:
            chunks.extend([source[start : child.start_byte].decode(), render(child)])
            start = child.end_byte
        return "".join(chunks) + source[start : node.end_byte].decode()

    result = render(body)
    if method:
        result = re.sub(r"assert\(\s*this\s*!=\s*NULL\s*\);", "", result)
        result = re.sub(r"assert\(\s*this\s*&&\s*", "assert(", result)
        result = re.sub(r"\bassert\(\s*this\s*\);", "", result)
    result = re.sub(r"CtlScalar\(\(parameter_gt\)\((\w+)\)\)", r"CtlScalar(\1)", result)
    # Ambiguous typedef casts are parsed as calls by a context-free C parser.
    result = re.sub(r"(?<![\w>])\(\((?:ctrl_gt|parameter_gt)\)\((CtlScalar\([^;()]*\))\)\)", r"\1", result)
    result = re.sub(r"(?<![\w>])\(\((?:ctrl_gt|parameter_gt)\)\(([-+.\deEfF]+)\)\)", r"CtlScalar(\1)", result)
    result = re.sub(
        r"\bthis->(iab|vab)\s*=\s*\(ctl_vector2_t\s*\*\)&([\w.>-]+);", r"this->\1 = \2.dat;", result
    )
    result = re.sub(r"\{\s*\n\s*\n", "{\n", result)
    # In C a reset writes the integer literal zero to each field. Empty
    # initialization also clears explicit fixed-point and enum fields.
    result = re.sub(r"((?:this->|[A-Za-z_]\w*->)[\w.\[\]]+\s*=\s*)0;", r"\g<1>{};", result)
    return result


def math_override(text):
    """Substitute native numeric types and remove the old scalar/complex/vector shim APIs."""
    if re.match(r"^static inline void ctl_vector2_sat_(?:circle_sq|rect)\(", text):
        return ""
    if re.match(r"^static inline void ctl_ct_i?park2?(?:_neg)?\(", text):
        return ""
    if re.search(
        r"^static inline \w+\s+ctl_(?:c(?:add|sub|mul|div|conj|abs|abs_sq)|vector[234]_(?:clear|copy|add|sub|scale|dot|mag_sq))\(",
        text,
    ):
        return ""
    if text.endswith("} ctl_complex_t;"):
        return "using ctl_complex_t = complex<CtlScalar>; ///< Complex phasor in the control domain."
    v = re.search(r"\} ctl_vector([234])_t, vector\1_gt;$", text)
    if v:
        n = v[1]
        return (
            f"using ctl_vector{n}_t = vector<CtlScalar, {n}>; ///< Ordered axis values.\n"
            f"using vector{n}_gt = ctl_vector{n}_t; ///< Equivalent vector spelling."
        )
    return None


def cpp_body(unit, docs, methods):
    """Put each control update directly on the type that owns the writable state."""
    grouped = defaultdict(list)
    blocks = []
    primary = Counter()
    fields = {
        record[2]: {item.name for item in declarations(text) if item.kind == "field"}
        for kind, text in unit.blocks
        if kind == "type" and (record := RECORD.fullmatch(text))
    }
    for kind, text in unit.blocks:
        if unit.name == MATH:
            substitute = math_override(text)
            if substitute is not None:
                if substitute:
                    blocks.append(("", substitute))
                continue
        if kind != "function":
            record = RECORD.fullmatch(text) if kind == "type" else None
            blocks.append((record[2] if record else "", docs.render(kind, text)))
            continue
        head = next(declarations(text))
        method = methods.get(head.name)
        if method:
            text = avoid_shadowing(text, fields[method.state])
            head = next(declarations(text))
        documentation = docs.render(kind, text).removesuffix(text)
        code = lower_body(text, methods, method)
        if head.name == "ctl_matrix2_eigenvalues_complex":
            code = re.sub(r"(eigenvalue[12])->(real|imag) = ([^;]+);", r"\1->\2(\3);", code)
        if not method:
            blocks.append(("", documentation + text.split("{", 1)[0] + code))
            continue
        documentation = re.sub(rf"(?m)^ *\* @param\[[^\]]+\] {method.receiver}\b.*\n", "", documentation)
        ret = text.split(head.name + "(", 1)[0].removeprefix("static inline ").strip()
        if unit.name in BORROWED_AXES:
            # A nullable vector parameter can have a different spelling from its destination field.
            for name, decl in head.args[1:]:
                if "ctl_vector2_t" in decl:
                    code = re.sub(
                        rf"this->([iv]ab)\s*=\s*{name};",
                        rf"this->\1 = {name} ? {name}->dat : nullptr;",
                        code,
                    )
        args = ", ".join(decl for _, decl in head.args[1:])
        const = " const" if method.const else ""
        grouped[method.state].append(f"{documentation}{ret} {method.name}({args}){const} {code}")
        primary[method.state] += 1

    result = []
    # A member may take a pointer to a configuration type defined below its class.
    for idx, (key, _) in enumerate(blocks):
        if key and any(re.search(rf"\b{key}\b", b) for _, b in blocks[:idx]):
            result.append(f"struct {key};")
        elif key and any(re.search(rf"\b{key}\b", m) for n, _ in blocks[:idx] for m in grouped.get(n, [])):
            result.append(f"struct {key};")
    for key, block in blocks:
        if key:
            block = re.sub(r"typedef struct\s*\w*\s*\{", "struct " + key + " {", block, count=1)
            block, aliases = block.rsplit("}", 1)
            block += "};"
            for alias in aliases.rstrip(";").split(",")[1:]:
                block += f"\nusing {alias.strip()} = {key}; ///< Alternate name for the same state."
        if key in grouped:
            section = "\n\n".join(grouped[key])
            before, suffix = block.rsplit("}", 1)
            block = before + "\n" + section + "\n}" + suffix
        result.append(block)
    if primary:
        result.append(
            f"using state = {primary.most_common(1)[0][0]}; ///< Primary state with its control operations."
        )
    code = "\n\n".join(result)
    if unit.name in BORROWED_AXES:
        # These ports borrow two live channels from either a two- or three-axis sample.
        # Keep the coordinate pointer, never reinterpret the enclosing vector object.
        code = re.sub(r"ctl_vector2_t\s*\*\s*([iv]ab);", r"const CtlScalar* \1;", code)
    return code
