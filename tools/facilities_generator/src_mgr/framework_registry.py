"""Facility-registry selection and transitive dependency helpers."""

from __future__ import annotations

import json
import re
from pathlib import Path


SDPE_C = "hardware_preset"
SDPE_CPP = "hardware_preset_cpp"
SDPE_PREFIXES = (SDPE_C + "|", SDPE_CPP + "|")


def load_registry(path: Path, repo: Path | None = None) -> dict:
    """Expose the hardware presets actually generated in this checkout, including ignored boards."""
    registry = json.loads(path.read_text(encoding="utf-8-sig"))
    if directory := registry.get("sdpe_presets"):
        _add_presets(registry["modules"]["ctl"], Path(repo or path.resolve().parents[3]), directory)
    return registry


def _add_presets(modules, repo, directory):
    """One Facility per generated entity and language. C++ does not depend on its C counterpart."""
    location = "${GMP_PRO_LOCATION}/"
    folder = repo / directory
    files = {
        path.relative_to(repo).as_posix(): path
        for path in sorted(folder.glob("*/*"))
        if path.suffix in (".h", ".hpp") and path.is_file()
    }

    def key(path):
        layer = SDPE_CPP if path.suffix == ".hpp" else SDPE_C
        return f"{layer}|{path.parent.name}|{path.stem}"

    for relative, path in files.items():
        cpp = path.suffix == ".hpp"
        body = path.read_text(encoding="utf-8-sig", errors="replace")
        brief = re.search(r"@brief\s+([^\n]+)", body)
        entry = {
            "type": "module", "sdpe_generated": True,
            "description": f"SDPE {'C++17' if cpp else 'C'} | " + (brief[1].strip() if brief else path.stem),
            "src_patterns": [], "inc_patterns": [location + relative], "inc_dirs": [location],
            "help_docs": [location + "tools/SDPE_v2/README.md", location + "tools/SDPE_v2/README_CN.md"],
            "depends_on": [],
        }
        if cpp:
            typename = re.search(r"\bstruct\s+([A-Za-z_]\w*)\s*\{", body)
            entry["sdpe_type"] = typename[1] if typename else path.stem
            entry["sdpe_members"] = re.findall(r"\bconstexpr\s+auto\s+([A-Za-z_]\w*)\s*=", body)
            if Path(relative).with_suffix(".h").as_posix() in files:
                entry["variant_of"] = "ctl|" + key(path.with_suffix(".h"))
        else:
            deps = set()
            for include in re.findall(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', body, re.MULTILINE):
                if include.startswith(directory + "/"):
                    deps.add("ctl|" + key(Path(include)))
                elif include in (
                    "ctl/component/hardware_preset/inverter_3ph/inverter_3ph_general.h",
                    "ctl/component/motor_control/consultant/unit_consultant.h",
                ):
                    # Both schema helpers are standalone. Their legacy owners would
                    # pull unrelated boards and platform services into the mirror.
                    entry["inc_patterns"].append(location + include)
            if re.search(r"^\s*#\s*define\s+.*\breal2(?:param|ctrl)\s*\(", body, re.MULTILINE):
                deps.add("ctl|math_block|_internal")
            entry["depends_on"] = sorted(deps)
        modules[key(path)] = entry


class RegistrySelectionError(ValueError):
    """Raised when a project selects an invalid Facility module graph."""


FLOAT_CONFIG = ("ctl", "component_f|_internal")


def portable_float(selected):
    """The portable float ABI cannot be mixed with core or CSP services."""
    return FLOAT_CONFIG in selected and not any(root in {"core", "csp"} for root, _ in selected)


def resolve_selected_modules(registry: dict, local_config: dict) -> list[tuple[str, str]]:
    """Return selected modules and their transitive dependencies in stable order."""
    selected = _resolve(registry, local_config, portable=False)
    if FLOAT_CONFIG in selected:
        # Ignore only optional platform edges of portable math. Explicit core or
        # Data Link requests still need the full application configuration.
        reduced = _resolve(registry, local_config, portable=True)
        if portable_float(reduced):
            return reduced
    return selected


def _resolve(registry, local_config, portable):
    modules = registry.get("modules", {})
    pending: list[tuple[str, str]] = []
    for item in local_config.get("selected_modules", []):
        root = item.get("root")
        module = item.get("module")
        if not isinstance(root, str) or not root or not isinstance(module, str) or not module:
            raise RegistrySelectionError(f"Invalid selected module entry: {item!r}")
        pending.append((root, module))

    resolved: list[tuple[str, str]] = []
    visited: set[tuple[str, str]] = set()
    while pending:
        root, module = pending.pop(0)
        key = (root, module)
        if key in visited:
            continue
        module_data = modules.get(root, {}).get(module)
        if not isinstance(module_data, dict):
            prefix = module + "|"
            descendants = [
                candidate
                for candidate, candidate_data in modules.get(root, {}).items()
                if candidate.startswith(prefix)
                and isinstance(candidate_data, dict)
                and candidate_data.get("type") == "module"
            ]
            if descendants:
                pending[0:0] = [(root, candidate) for candidate in descendants]
                continue
            raise RegistrySelectionError(f"Facility module is not registered: {root}|{module}")
        visited.add(key)
        resolved.append(key)
        for dependency in module_data.get("depends_on", []):
            if portable and dependency in module_data.get("platform_dependencies", ()):
                continue
            if not isinstance(dependency, str) or "|" not in dependency:
                raise RegistrySelectionError(
                    f"Invalid dependency {dependency!r} declared by {root}|{module}"
                )
            dependency_root, dependency_module = dependency.split("|", 1)
            pending.append((dependency_root, dependency_module))

    selected_csps = [module for root, module in resolved if root == "csp"]
    if len(selected_csps) > 1:
        formatted = ", ".join(f"csp|{module}" for module in selected_csps)
        raise RegistrySelectionError(
            "A project may resolve at most one concrete CSP; "
            f"multiple CSP modules were selected: {formatted}"
        )
    return resolved
