"""A small, dependency-free xacro expander (subset).

Supports the constructs that cover most robot description files:
``xacro:property``, ``xacro:macro`` with parameters and defaults,
``xacro:include`` (relative paths and ``$(find pkg)`` via a package map),
``xacro:arg``, ``xacro:if`` / ``xacro:unless``, and ``${...}`` expressions
evaluated with a restricted namespace (math functions only).

Not supported: ``xacro:insert_block`` with complex blocks, Python blocks,
``$(eval ...)`` / ``$(anon ...)`` substitutions. Unsupported constructs are
reported as warnings by the checker instead of failing silently.
"""

from __future__ import annotations

import ast
import copy
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

XACRO_NS = "http://www.ros.org/wiki/xacro"
_EXPR = re.compile(r"\$\{([^}]*)\}")
_SUBST = re.compile(r"\$\((\w+)\s+([^)]*)\)")


class XacroError(Exception):
    pass


def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _is_xacro(tag: str) -> bool:
    return tag.startswith("{" + XACRO_NS + "}")


_SAFE_NAMES = {k: getattr(math, k) for k in dir(math) if not k.startswith("_")}
_SAFE_NAMES.update({"True": True, "False": False})


def _eval_expr(expr: str, scope: dict):
    """Evaluate a ${...} expression with math + scope names only."""
    tree = ast.parse(expr.strip(), mode="eval")
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom, ast.Attribute)):
            raise XacroError(f"unsupported expression: ${{{expr}}}")
    names = dict(_SAFE_NAMES)
    names.update(scope)
    try:
        return eval(compile(tree, "<xacro>", "eval"), {"__builtins__": {}}, names)
    except Exception as exc:
        raise XacroError(f"cannot evaluate ${{{expr}}}: {exc}") from exc


def _stringify(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return repr(value)
    return str(value)


class _Expander:
    def __init__(self, base_dir: Path, package_map: dict[str, str] | None):
        self.base_dir = base_dir
        self.package_map = package_map or {}
        self.properties: dict = {}
        self.macros: dict[str, tuple[list[tuple[str, str | None]], ET.Element]] = {}
        self.warnings: list[str] = []

    # -- substitutions -------------------------------------------------
    def _subst(self, text: str, scope: dict) -> str:
        def repl_subst(m: re.Match) -> str:
            cmd, arg = m.group(1), m.group(2).strip()
            if cmd == "find":
                if arg in self.package_map:
                    return self.package_map[arg]
                raise XacroError(f"package '{arg}' not in --package map")
            if cmd == "arg":
                if arg in scope:
                    return _stringify(scope[arg])
                raise XacroError(f"undefined xacro arg '{arg}'")
            raise XacroError(f"unsupported substitution $({cmd} ...)")

        text = _SUBST.sub(repl_subst, text)

        def repl_expr(m: re.Match) -> str:
            return _stringify(_eval_expr(m.group(1), scope))

        return _EXPR.sub(repl_expr, text)

    def _scope(self, local: dict | None = None) -> dict:
        scope = dict(self.properties)
        if local:
            scope.update(local)
        return scope

    # -- main walk ------------------------------------------------------
    def expand_children(self, parent: ET.Element, local: dict | None = None) -> None:
        i = 0
        while i < len(parent):
            child = parent[i]
            if _is_xacro(child.tag):
                replacement = self._handle_xacro(child, local)
                parent.remove(child)
                for j, node in enumerate(replacement):
                    parent.insert(i + j, node)
                i += len(replacement)
            else:
                self._expand_element(child, local)
                i += 1

    def _expand_element(self, el: ET.Element, local: dict | None = None) -> None:
        scope = self._scope(local)
        for key, value in list(el.attrib.items()):
            if "${" in value or "$(" in value:
                el.set(_local(key) if _is_xacro(key) else key,
                       self._subst(value, scope))
        if el.text and ("${" in el.text or "$(" in el.text):
            el.text = self._subst(el.text, scope)
        self.expand_children(el, local)

    def _handle_xacro(self, el: ET.Element, local: dict | None) -> list[ET.Element]:
        kind = _local(el.tag)
        scope = self._scope(local)

        if kind == "property":
            name = el.get("name", "")
            raw = el.get("value", "")
            if raw.startswith("${") and raw.endswith("}"):
                self.properties[name] = _eval_expr(raw[2:-1], scope)
            else:
                text = self._subst(raw, scope)
                try:
                    self.properties[name] = float(text)
                except ValueError:
                    self.properties[name] = text
            return []

        if kind == "arg":
            name = el.get("name", "")
            if name not in self.properties:
                self.properties[name] = el.get("default", "")
            return []

        if kind == "macro":
            name = el.get("name", "")
            params = []
            for token in el.get("params", "").split():
                if ":=" in token:
                    pname, default = token.split(":=", 1)
                    params.append((pname, default))
                elif token.startswith("*"):
                    self.warnings.append(
                        f"macro '{name}': block param '{token}' not supported")
                else:
                    params.append((token, None))
            self.macros[name] = (params, el)
            return []

        if kind == "include":
            filename = self._subst(el.get("filename", ""), scope)
            path = Path(filename)
            if not path.is_absolute():
                path = self.base_dir / path
            if not path.exists():
                raise XacroError(f"include file not found: {filename}")
            included = ET.parse(path).getroot()
            saved = self.base_dir
            self.base_dir = path.parent
            try:
                self.expand_children(included, local)
            finally:
                self.base_dir = saved
            return list(included)

        if kind in ("if", "unless"):
            raw = el.get("value", "")
            cond = _eval_expr(raw[2:-1], scope) if raw.startswith("${") \
                else raw.lower() in ("true", "1")
            keep = bool(cond) if kind == "if" else not bool(cond)
            if not keep:
                return []
            wrapper = ET.Element("wrapper")
            for child in list(el):
                wrapper.append(copy.deepcopy(child))
            self.expand_children(wrapper, local)
            return list(wrapper)

        if kind in self.macros:
            params, macro_el = self.macros[kind]
            local_scope = dict(local or {})
            for pname, default in params:
                if pname in el.attrib:
                    raw = el.get(pname)
                    local_scope[pname] = (
                        _eval_expr(raw[2:-1], scope)
                        if raw.startswith("${") and raw.endswith("}")
                        else self._subst(raw, scope))
                elif default is not None:
                    local_scope[pname] = (
                        _eval_expr(default[2:-1], scope)
                        if default.startswith("${") else default)
                else:
                    raise XacroError(
                        f"macro '{kind}' missing required param '{pname}'")
            wrapper = ET.Element("wrapper")
            for child in list(macro_el):
                wrapper.append(copy.deepcopy(child))
            self.expand_children(wrapper, local_scope)
            return list(wrapper)

        self.warnings.append(f"unsupported xacro element <xacro:{kind}> dropped")
        return []


def is_xacro(xml_text: str, filename: str = "") -> bool:
    return filename.endswith(".xacro") or XACRO_NS in xml_text or "<xacro:" in xml_text


def expand_xacro(xml_text: str, base_dir: str | Path = ".",
                 package_map: dict[str, str] | None = None
                 ) -> tuple[str, list[str]]:
    """Expand xacro to plain URDF XML text. Returns (xml, warnings)."""
    root = ET.fromstring(xml_text)
    expander = _Expander(Path(base_dir), package_map)
    # strip xacro namespace declarations from attributes
    for el in root.iter():
        for key in list(el.attrib):
            if _is_xacro(key):
                el.set(_local(key), el.attrib.pop(key))
    expander.expand_children(root)
    return ET.tostring(root, encoding="unicode"), expander.warnings
