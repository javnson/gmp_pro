"""Standalone C++17 hardware presets built from resolved SDPE model values."""

from __future__ import annotations

import json
import re
from typing import TYPE_CHECKING

from .model import HardwareEntity, HardwareValue, SDPEError
from .util import macro_name

if TYPE_CHECKING:
    from .generator import HeaderGenerator


_KEYWORDS = set("""
    alignas alignof and and_eq asm auto bitand bitor bool break case catch char char8_t char16_t char32_t
    class compl concept const consteval constexpr constinit const_cast continue co_await co_return co_yield
    decltype default delete do double dynamic_cast else enum explicit export extern false float for friend
    goto if inline int long mutable namespace new noexcept not not_eq nullptr operator or or_eq private
    protected public register reinterpret_cast requires return short signed sizeof static static_assert
    static_cast struct switch template this thread_local throw true try typedef typeid typename union
    unsigned using virtual void volatile wchar_t while xor xor_eq
""".split())

# Only translate the arithmetic subset understood by SDPE. A peripheral handle,
# a function-like board macro or a user code section is not a host-side constant.
_TOKEN = re.compile(
    r"(?P<hex>0[xX][0-9a-fA-F]+[uUlL]*)"
    r"|(?P<real>(?:(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+)[fFlL]?|\d+[fF])"
    r"|(?P<integer>\d+[uUlL]*)"
    r"|(?P<symbol>[a-zA-Z_]\w*)"
    r"|(?P<op>\s+|<<|>>|<=|>=|==|!=|&&|\|\||[()+*/%&|^~<>!?:-])"
)
_STRING = re.compile(r'"(?:[^"\\\r\n]|\\.)*"')


def cpp_identifier(value: str) -> str:
    """Use lower-case names distinct from C macros and C++ reserved identifiers."""

    name = macro_name(value).lower().lstrip("_")
    return "sdpe_" + name if name[0].isdigit() or name in _KEYWORDS else name


def _comment(text: str) -> str:
    return " ".join(text.split()).replace("*/", "* /").replace("@", "&#64;").replace("\\", "&#92;")


class _Preset:
    """Resolve references in one entity tree. Only publish the root and its local slots."""

    def __init__(self, gen: HeaderGenerator, entity: HardwareEntity):
        self.gen = gen
        self.entity = entity
        self.definitions: dict[str, HardwareValue] = {}
        self.public: dict[str, str] = {}
        self.resolved: dict[str, str | None] = {}
        self.active: set[str] = set()
        self.members: dict[str, str] = {}
        self.collect(entity, "")
        self.reserved = {cpp_identifier(entity.id), "scalar_type", "entity_id", "schema_id", "display_name"}

    def collect(self, entity: HardwareEntity, slot: str | None) -> None:
        gen = self.gen
        schema = gen.library.schema(entity.schema_id)
        prefix = gen.prefix(entity, schema)

        def register(item: HardwareValue) -> None:
            previous = self.definitions.setdefault(item.macro, item)
            if previous.expression != item.expression:
                raise SDPEError(f"Conflicting definitions of {item.macro} in {self.entity.id}.")
            if slot is not None:
                self.public[item.macro] = cpp_identifier(slot + item.macro.removeprefix(prefix + "_"))

        for item in gen.configured_values(entity, schema, prefix):
            register(item)
        for comp in entity.components.values():
            inline = slot is not None and comp.inline and not comp.overrides
            self.collect(comp.entity, slot + comp.slot + "_" if inline else None)
            if comp.overrides:
                for item in gen.override_values(comp, entity, schema):
                    register(item)

    def translate(self, item: HardwareValue) -> str | None:
        """Return a constexpr expression or None for a symbolic target binding."""

        text = item.expression.strip()
        if _STRING.fullmatch(text):
            return text
        if not text or any(marker in text for marker in ("//", "/*", "++", "--", "->")):
            return None
        # A literal or parenthesized literal needs only one cast, even at a
        # parameter/ctrl boundary. Preserve integer tokens for raw counters.
        literal = text
        while literal.startswith("(") and literal.endswith(")"):
            literal = literal[1:-1].strip()
        number = _TOKEN.fullmatch(literal.lstrip("+-"))
        if number and number.lastgroup in ("real", "integer", "hex"):
            if number.lastgroup == "real":
                return f"static_cast<Scalar>({literal.rstrip('fFlL')})"
            if item.domain != "raw":
                return f"static_cast<Scalar>({literal})"
            return literal
        parts = []
        pos = 0
        while pos < len(text):
            match = _TOKEN.match(text, pos)
            if match is None:
                return None
            pos = match.end()
            token = match.group()
            if match.lastgroup == "real":
                # A C 'f' suffix must not round a double instantiation to float first.
                token = f"static_cast<Scalar>({token.rstrip('fFlL')})"
            elif match.lastgroup == "symbol":
                if token in ("real2param", "real2ctrl") and text[pos:].lstrip().startswith("("):
                    token = "static_cast<Scalar>"
                elif token in self.definitions:
                    reference = self.resolve(token)
                    if reference is None:
                        return None
                    token = reference
                elif token not in ("true", "false"):
                    return None
            parts.append(token)
        result = "".join(parts)
        if item.domain != "raw":
            result = f"static_cast<Scalar>({result})"
        return result

    def resolve(self, macro: str) -> str | None:
        """Order dependent members before users and inline non-public child values."""

        if macro in self.resolved:
            return self.resolved[macro]
        if macro in self.active:
            raise SDPEError(f"Cyclic C++ parameter reference in {self.entity.id}: {macro}")
        self.active.add(macro)
        item = self.definitions[macro]
        value = self.translate(item)
        self.active.remove(macro)
        if macro in self.public:
            name = self.public[macro]
            brief = _comment(item.description)
            if item.unit:
                brief += f" [{_comment(item.unit)}]"
            if value is None:
                name += "_expression"
                brief += " Target expression, retained as text."
                expression = json.dumps(item.expression, ensure_ascii=False)
            else:
                expression = value
                value = name
            if name in self.reserved or name in self.members:
                raise SDPEError(f"Duplicate C++ member '{name}' in {self.entity.id}.")
            self.members[name] = (
                f"    /** @brief {brief} */\n"
                f"    inline static constexpr auto {name} = {expression};"
            )
        elif value is not None and not _STRING.fullmatch(value):
            value = f"({value})"
        self.resolved[macro] = value
        return value


def render_cpp_header(gen: HeaderGenerator, entity: HardwareEntity) -> str:
    """Emit one portable header without including C macros or target SDK headers."""

    preset = _Preset(gen, entity)
    for key in preset.public:
        preset.resolve(key)
    title = entity.display_name or entity.id
    name = cpp_identifier(entity.id)
    body = "\n\n".join(preset.members.values())
    return f"""/**
 * @file {entity.id}.hpp
 * @brief SDPE hardware preset for {_comment(title)}.
 * @details Generated by tools/SDPE_v2 from the hardware schema and entity. Do not edit.
 */
#pragma once

#include <type_traits>

namespace gmp::hardware_preset
{{
/**
 * @brief {_comment(title)}
 * @tparam Scalar Floating-point type for physical parameters, float or double.
 */
template <typename Scalar = float> struct {name}
{{
    static_assert(std::is_same_v<Scalar, float> || std::is_same_v<Scalar, double>,
                  "Select float or double for hardware parameters.");
    using scalar_type = Scalar; ///< Type of real-valued hardware parameters.
    inline static constexpr auto entity_id = {json.dumps(entity.id)}; ///< SDPE entity identifier.
    inline static constexpr auto schema_id = {json.dumps(entity.schema_id)}; ///< SDPE schema identifier.
    inline static constexpr auto display_name = {json.dumps(title, ensure_ascii=False)}; ///< Hardware model.

{body}
}};
}} // namespace gmp::hardware_preset
"""
