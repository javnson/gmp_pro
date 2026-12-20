"""Read the Doxygen contracts on C declarations before the preprocessor removes them."""

from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import re
from tree_sitter import Language, Parser
import tree_sitter_c

LANG = Language(tree_sitter_c.language())
TAG = re.compile(r"[@\\]param\s*(?:\[([^\]]+)\])?\s*(\w+)\s*([^\n]*)")
DOC = re.compile(r"/\*(?:\*|!)(?!<)(?:(?!\*/)[\s\S])*?\*/|(?://(?:/|!)(?!<)[^\n]*\n[ \t]*)+")


def read(path):
    data = path.read_bytes()
    try:
        return data.decode("utf-8-sig").replace("\r\n", "\n")
    except UnicodeDecodeError:
        return data.decode("gb18030").replace("\r\n", "\n")


def ident(node):
    while node:
        if node.type in {"identifier", "field_identifier", "type_identifier"}:
            return node.text.decode()
        node = node.child_by_field_name("declarator")
    return ""


def clean(doc):
    return re.sub(r"^[ \t]*(?:/\*[\*!]|///|//!|\*)[ ]?", "", re.sub(r"\*/\s*$", "", doc), flags=re.M).strip()


@dataclass
class Item:
    kind: str
    name: str
    row: int
    end: int
    args: tuple
    typename: str
    body: str
    doc: str = ""
    start: int = -1
    tail: str = ""


def declarations(text):
    """Keep line positions stable while parsing unexpanded C, including conditional APIs."""
    lines = text.splitlines()
    # Include both sides of model selection switches. String literal contents and
    # comments cannot become declarations. Linkage braces have no C meaning.
    masked = re.sub(r'^\s*extern "C"\s*\{', lambda m: "\n" * m[0].count("\n"), text, flags=re.M)
    masked = re.sub(
        r"(?<=#ifdef __cplusplus)\s*}\s*(?=#endif)", lambda m: "\n" * m[0].count("\n"), masked, flags=re.M
    )
    masked = re.sub(
        r"^[ \t]*#(?!\s*define\b)[^\n]*(?:\\\n[^\n]*)*", lambda m: "\n" * m[0].count("\n"), masked, flags=re.M
    )
    masked = masked.replace("GMP_STATIC_INLINE", "static inline").replace("GMP_INLINE", "inline")
    tree = Parser(LANG).parse(masked.encode())
    docs = {}
    for m in DOC.finditer(text):
        end = text.count("\n", 0, m.end())
        i = end + (not m[0].startswith("//"))
        while i < len(lines) and not lines[i].strip():
            i += 1
        s = clean(m[0])
        if not re.search(r"[@\\](?:file\b|addtogroup|defgroup|[{}])", s):
            docs[i] = (text.count("\n", 0, m.start()), s)

    def item(kind, name, node, typename="", args=()):
        row = node.start_point.row
        end = node.end_point.row
        start, doc = docs.get(row, (row, ""))
        tail = ""
        if kind in ("field", "enumvalue", "macro"):
            end = row if kind == "macro" else end
            match = re.search(r"(?:/{2,3}[!<]*|/\*[*!]<)\s*(.+?)(?:\s*\*/)?\s*$", lines[end])
            if match:
                tail = match[1]
        return Item(kind, name, row, end, args, typename, node.text.decode(), doc, start, tail)

    def members(node):
        if node.type == "field_declaration":
            for decl in node.children_by_field_name("declarator"):
                sym = ident(decl)
                if sym:
                    yield item("field", sym, node, node.child_by_field_name("type").text.decode())
        elif node.type == "enumerator":
            yield item("enumvalue", node.child_by_field_name("name").text.decode(), node)
        for child in node.named_children:
            if child.type not in ("comment", "function_declarator"):
                yield from members(child)

    for node in tree.root_node.named_children:
        if node.type in ("preproc_def", "preproc_function_def"):
            key = node.child_by_field_name("name").text.decode()
            if node.child_by_field_name("value") is not None or node.type == "preproc_function_def":
                yield item("macro", key, node)
        elif node.type == "enum_specifier":
            yield item("type", "", node, "enum_specifier")
            yield from members(node)
        elif node.type == "type_definition":
            name = ident(node.child_by_field_name("declarator"))
            if name:
                t = node.child_by_field_name("type")
                yield item("type", name, node, t.type)
                yield from members(t)
        elif node.type in ("function_definition", "declaration"):
            decl = node.child_by_field_name("declarator")
            while decl and decl.type == "pointer_declarator":
                decl = decl.child_by_field_name("declarator")
            if decl and decl.type == "function_declarator":
                args = []
                for arg in decl.child_by_field_name("parameters").named_children:
                    n = ident(arg.child_by_field_name("declarator"))
                    if n:
                        args.append((n, arg.text.decode()))
                ty = node.child_by_field_name("type")
                yield item("function", ident(decl), node, ty.text.decode() if ty else "", tuple(args))


def block(body):
    lines = ["/**"]
    lines.extend(" * " + line.rstrip() if line.strip() else " *" for line in body.splitlines())
    return "\n".join([*lines, " */"])


def label(symbol):
    return symbol.removeprefix("ctl_").removesuffix("_t").replace("_", " ").strip()


def caption(path):
    for match in DOC.finditer(read(path)):
        doc = clean(match.group())
        if "@file" in doc and (brief := re.search(r"@brief\s+([^\n]+)", doc)):
            return brief[1].rstrip()
    return label(path.stem) + " component."


ARG_DOC = {
    "A": "Input sample in the control domain.",
    "min_val": "Inclusive lower bound in input units.",
    "max_val": "Inclusive upper bound in input units.",
    "obj": "Bound memory view and its caller-owned storage.",
    "idx": "Zero-based sample index within the selected channel.",
    "value": "Sample to store if the computed offset is within capacity.",
    "depth": "Number of consecutive samples allocated per channel.",
    "dim": "Zero-based channel index.",
    "dim1": "Zero-based channel-group index.",
    "dim2": "Zero-based channel index within the group.",
    "max_dim2": "Number of channels allocated to each group.",
}


ABI_DOC = {
    "byte_gt": "Byte used to address raw buffers.",
    "fast_gt": "Native fast signed integer for status flags and counters.",
    "fast16_gt": "Fast signed integer with at least 16 bits.",
    "fast32_gt": "Fast signed integer with at least 32 bits.",
    "time_gt": "Unsigned tick count with modulo-2^32 wraparound.",
    "size_gt": "Number of addressable elements in a memory view.",
    "addr_gt": "Unsigned integer large enough to hold a host address.",
    "addr16_gt": "16-bit offset for compact address tables.",
    "addr32_gt": "32-bit offset for address tables.",
    "diff_gt": "Signed difference between indices.",
    "param_gt": "Integer configuration value.",
    "adc_gt": "Raw unsigned ADC sample in converter counts.",
    "dac_gt": "Signed DAC command in converter counts.",
    "pwm_gt": "PWM compare value in timer counts.",
    "ctrl_gt": "Selected arithmetic type for control inputs, outputs and state.",
    "parameter_gt": "Selected arithmetic type for initialization and tuning.",
    "real_gt": "Double-precision intermediate used by the CTL real-number interface.",
    "saturation_static_inline": "Clamp a control value to the inclusive lower and upper bounds.",
    "abs_static_inline": "Compute the absolute value in the control domain.",
}


class Contracts:
    """Attach the canonical descriptions to corresponding declarations in the generated template."""

    def __init__(self, paths):
        self.docs = {}
        self.fields = {}
        for path in paths:
            fields = {}
            for a in declarations(read(path)):
                if a.kind == "type" and a.name:
                    fields = self.fields.setdefault(a.name, {})
                if a.kind in ("field", "enumvalue"):
                    if a.tail or a.doc:
                        fields[a.name] = (a.doc or a.tail).removeprefix("@brief ").strip()
                elif a.doc:
                    self.docs[a.name] = a
                    if a.kind == "macro":
                        self.docs[a.name.lower()] = a

    def constant(self, key):
        sym = key.removesuffix("_expression")
        desc = next((a.doc for n, a in self.docs.items() if n.lower() == sym), "")
        if not desc:
            desc = "@brief " + label(sym).capitalize() + "."
        if key.endswith("_expression"):
            desc += "\n@note External symbol or formula preserved as text. Supply the board definition before using it numerically."
        return block(desc)

    def render(self, kind, text):
        if kind == "constant":
            return self.constant(re.search(r"(\w+)\s*=", text)[1]) + "\n" + text
        if text.startswith("template<class R>"):
            op = re.search("scalar_(\\w+)", text)[1]
            operation = {"mul": "product", "div": "quotient", "add": "sum", "sub": "difference"}[op]
            return (
                block(
                    "@brief Evaluate a " + operation + " using the CTL control-domain casts.\n"
                    "@tparam R Arithmetic type of the right operand.\n@param[in] a Left operand in the control domain.\n"
                    "@param[in] b Right operand."
                    + (" Must be nonzero." if op == "div" else "")
                    + "\n@return The "
                    + operation
                    + " cast back to the selected scalar."
                )
                + "\n"
                + text
            )
        items = list(declarations(text))
        if not items:
            return (
                block("@brief Internal data for " + label(re.split(r"[=\[;]", text)[0].split()[-1]) + ".")
                + "\n"
                + text
            )
        head = items[0]
        ref = self.docs.get(head.name)
        desc = ref.doc if ref else ""
        if head.name in ABI_DOC:
            desc = "@brief " + ABI_DOC[head.name]
        if head.kind == "function":
            if not desc:
                desc = "@brief " + label(head.name).capitalize() + "."
            # Definitions can spell their formal names differently from C prototypes.
            rename = {i[0]: j[0] for i, j in zip(ref.args, head.args)} if ref else {}
            seen = set()

            def update(match):
                direction, key, body = match.groups()
                target = rename.get(key, key)
                if target not in {n for n, _ in head.args} or target in seen:
                    return ""
                seen.add(target)
                return "@param[" + (direction or "in") + "] " + target + " " + body

            desc = TAG.sub(update, desc)
            for key, declaration in head.args:
                if key in seen:
                    continue
                direct = "in,out" if "*" in declaration and "const " not in declaration else "in"
                if head.name.startswith("ctl_mem_get_"):
                    direct = "in"
                desc += f"\n@param[{direct}] {key} " + ARG_DOC[key]
            if head.name == "abs_static_inline":
                desc += "\n@return Magnitude of the input."
            if head.name == "saturation_static_inline":
                desc += "\n@return Input value limited to the specified interval."
            if head.typename != "void" and not re.search("@(?:return|retval)", desc):
                if not head.name.startswith("ctl_mem_get_"):
                    raise ValueError("Missing return value documentation for " + head.name)
                desc += "\n@return Stored sample, or zero if the computed offset is outside the bound buffer."
            if kind == "prototype":
                desc += (
                    "\n@note Declaration only. A matching application specialization is required before use."
                )
        else:
            if not desc:
                desc = "@brief " + (label(head.name).capitalize() or "Control selection codes") + "."
            lines = text.splitlines()
            fields = self.fields.get(head.name, {})
            done = set()
            for a in reversed(items):
                if a.kind not in ("field", "enumvalue") or a.row in done:
                    continue
                done.add(a.row)
                fallback = (
                    "Elements in CTL component order, indexed from zero."
                    if a.name == "dat"
                    else label(a.name).capitalize() + "."
                )
                field = fields.get(a.name, fallback)
                if a.kind == "enumvalue" and a.row == head.row:
                    continue
                lines[a.row : a.row] = [block("@brief " + field)]
            text = "\n".join(lines)
        # C links refer to global names whereas C++ contracts are class members.
        desc = re.sub(r"[@\\]ref\s+(\w+)", r"`\1`", desc)
        desc = re.sub(r"(?m)^[ \t]*[@\\]ingroup[^\n]*\n?", "", desc)
        return block(desc.strip()) + "\n" + text
