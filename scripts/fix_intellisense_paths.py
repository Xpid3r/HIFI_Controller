from __future__ import annotations

import json
import os
import re
from pathlib import Path

Import("env")


def _normalize(path_str: str) -> str:
    return path_str.replace("\\", "/")


def _load_jsonc(path: Path):
    text = path.read_text(encoding="utf-8")
    filtered_lines = [
        line for line in text.splitlines() if not line.lstrip().startswith("//")
    ]
    return json.loads("\n".join(filtered_lines))


def _resolve_existing_path(path_str: str) -> str | None:
    path = Path(path_str)
    if path.is_dir():
        return _normalize(str(path))

    if path.name.lower() == "include" and path.parent.is_dir():
        return _normalize(str(path.parent))

    return None


def _sanitize_compile_commands(path: Path) -> None:
    if not path.is_file():
        return

    data = json.loads(path.read_text(encoding="utf-8"))
    changed = False

    include_pattern = re.compile(r"-I(?P<path>(?:[A-Za-z]:)?[^\" ]+)")

    for entry in data:
        command = entry.get("command", "")

        def replace(match: re.Match[str]) -> str:
            nonlocal changed
            include_path = match.group("path")
            replacement = _resolve_existing_path(include_path)
            if replacement and replacement != _normalize(include_path):
                changed = True
                return f"-I{replacement}"
            return match.group(0)

        entry["command"] = include_pattern.sub(replace, command)

    if changed:
        path.write_text(json.dumps(data, indent=4), encoding="utf-8")
        print(f"Sanitized IntelliSense paths in {path}")


def _sanitize_c_cpp_properties(path: Path) -> None:
    if not path.is_file():
        return

    data = _load_jsonc(path)
    changed = False

    for config in data.get("configurations", []):
        for key in ("includePath",):
            if key not in config:
                continue

            sanitized_paths = []
            for include_path in config[key]:
                replacement = _resolve_existing_path(include_path)
                if replacement and replacement != _normalize(include_path):
                    sanitized_paths.append(replacement)
                    changed = True
                else:
                    sanitized_paths.append(include_path)
            config[key] = sanitized_paths

        browse = config.get("browse", {})
        if "path" in browse:
            sanitized_browse_paths = []
            for browse_path in browse["path"]:
                replacement = _resolve_existing_path(browse_path)
                if replacement and replacement != _normalize(browse_path):
                    sanitized_browse_paths.append(replacement)
                    changed = True
                else:
                    sanitized_browse_paths.append(browse_path)
            browse["path"] = sanitized_browse_paths

    if changed:
        path.write_text(json.dumps(data, indent=4), encoding="utf-8")
        print(f"Sanitized IntelliSense paths in {path}")


def _run(target=None, source=None, env=None, **_kwargs) -> None:
    if env is None:
        return

    project_dir = Path(env["PROJECT_DIR"])
    build_dir = Path(env.subst("$BUILD_DIR"))

    _sanitize_compile_commands(build_dir / "compile_commands.json")
    _sanitize_c_cpp_properties(project_dir / ".vscode" / "c_cpp_properties.json")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", _run)
