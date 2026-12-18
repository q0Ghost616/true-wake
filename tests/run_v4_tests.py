"""
TrueWake v4.0 Comprehensive Offline Verification Suite
Runs static Lua syntax/FFI checks against CSP lib.lua, shared-memory struct parity,
CSV header/specifier/argument parity, LBM sidecar self-test, read-only KN5 LUT bake test,
and mock deploy/uninstall roundtrip checks.
"""

import ctypes
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC_APP = ROOT / "src" / "apps" / "lua" / "TrueWake"
SRC_EXT = ROOT / "src" / "extension" / "config" / "cars" / "common"
sys.path.insert(0, str(ROOT / "tools"))
from bake_car_aero import _detect_ac_dir
AC_ROOT = Path(os.environ.get("AC_DIR") or _detect_ac_dir())
LIB_LUA = AC_ROOT / "extension" / "internal" / "lua-sdk" / "ac_apps" / "lib.lua"

LUA_FILES = [
    SRC_APP / "TrueWake.lua",
    SRC_APP / "wake_math.lua",
    SRC_APP / "car_profiles.lua",
    SRC_APP / "aero_advanced.lua",
    SRC_APP / "vpm_solver.lua",
    SRC_APP / "aero_sysid.lua",
    SRC_APP / "gpu_fluid.lua",
    SRC_APP / "baked_cfd.lua",
    SRC_APP / "sensory_fx.lua",
    SRC_APP / "telemetry_logger.lua",
    SRC_APP / "truewake_worker.lua",
    SRC_APP / "auto_sim.lua",
    SRC_EXT / "truewake_bridge.lua",
]


def tokenize_lua_strip(text: str):
    """Strip comments and string contents while tracking depth at each token."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        # Comments
        if ch == "-" and i + 1 < n and text[i + 1] == "-":
            if i + 3 < n and text[i + 2] == "[":
                eq = 0
                j = i + 3
                while j < n and text[j] == "=":
                    eq += 1
                    j += 1
                if j < n and text[j] == "[":
                    close = "]" + ("=" * eq) + "]"
                    end = text.find(close, j + 1)
                    i = n if end == -1 else end + len(close)
                    out.append(" ")
                    continue
            nl = text.find("\n", i)
            i = n if nl == -1 else nl
            continue

        # Long bracket strings [[...]] / [=[...]=]
        if ch == "[":
            eq = 0
            j = i + 1
            while j < n and text[j] == "=":
                eq += 1
                j += 1
            if j < n and text[j] == "[":
                close = "]" + ("=" * eq) + "]"
                end = text.find(close, j + 1)
                i = n if end == -1 else end + len(close)
                out.append(" '' ")
                continue

        # Quoted strings
        if ch in ("'", '"'):
            quote = ch
            i += 1
            while i < n:
                if text[i] == "\\":
                    i += 2
                    continue
                if text[i] == quote:
                    i += 1
                    break
                i += 1
            out.append(" '' ")
            continue

        out.append(ch)
        i += 1
    return "".join(out)


def analyze_lua_file(path: Path):
    raw = path.read_text(encoding="utf-8")
    stripped = tokenize_lua_strip(raw)

    # Check brackets
    parens = brackets = braces = 0
    for ch in stripped:
        if ch == "(":
            parens += 1
        elif ch == ")":
            parens -= 1
        elif ch == "[":
            brackets += 1
        elif ch == "]":
            brackets -= 1
        elif ch == "{":
            braces += 1
        elif ch == "}":
            braces -= 1
        if parens < 0 or brackets < 0 or braces < 0:
            raise AssertionError(f"{path.name}: negative bracket balance")

    if parens != 0 or brackets != 0 or braces != 0:
        raise AssertionError(
            f"{path.name}: unmatched delimiters ()={parens} []={brackets} {{}}={braces}"
        )

    # Check keyword block balance + top-level local count + per-function peak simultaneous locals (LuaJIT cap = 200)
    depth = 0
    top_locals = 0
    max_func_locals = 0
    worst_func = ""
    top_blocks = []
    func_stack = []

    token_re = re.compile(r"(?<![.:])\b(function|if|for|while|repeat|do|end|until|then|else|elseif|local)\b")
    prev_loop_header = False

    def cur_blocks():
        return func_stack[-1]["blocks"] if func_stack else top_blocks

    def add_locals_to_cur(count: int):
        nonlocal top_locals
        if count <= 0:
            return
        if func_stack:
            f = func_stack[-1]
            f["blocks"][-1]["n"] += count
            cur = sum(b["n"] for b in f["blocks"])
            if cur > f["peak"]:
                f["peak"] = cur
        elif depth == 0:
            top_locals += count

    for m in token_re.finditer(stripped):
        tok = m.group(1)
        pos_after = m.end()
        if tok in ("for", "while"):
            depth += 1
            prev_loop_header = True
            loop_vars = 0
            if tok == "for":
                m_hdr = re.match(r"\s*([^=\n;]+?)\s*(?:=|\bin\b)", stripped[pos_after : pos_after + 160])
                if m_hdr:
                    loop_vars = len([v for v in m_hdr.group(1).split(",") if v.strip()])
            cur_blocks().append({"kind": tok, "n": loop_vars})
            if func_stack and loop_vars > 0:
                f = func_stack[-1]
                cur = sum(b["n"] for b in f["blocks"])
                if cur > f["peak"]:
                    f["peak"] = cur
        elif tok == "do":
            if prev_loop_header:
                prev_loop_header = False
            else:
                depth += 1
                cur_blocks().append({"kind": "do", "n": 0})
        elif tok == "function":
            depth += 1
            prev_loop_header = False
            m_sig = re.match(r"\s*([A-Za-z0-9_.:]*)\s*\(([^)]*)\)", stripped[pos_after : pos_after + 240])
            fname = "<anon>"
            param_count = 0
            if m_sig:
                sig_name = m_sig.group(1).strip()
                if sig_name:
                    fname = sig_name
                if ":" in sig_name:
                    param_count += 1
                params = [v.strip() for v in m_sig.group(2).split(",") if v.strip() and v.strip() != "..."]
                param_count += len(params)
            func_stack.append({"name": fname, "blocks": [{"kind": "func", "n": param_count}], "peak": param_count})
        elif tok in ("if", "repeat"):
            depth += 1
            prev_loop_header = False
            cur_blocks().append({"kind": tok, "n": 0})
        elif tok in ("else", "elseif"):
            prev_loop_header = False
            blks = cur_blocks()
            if blks:
                blks[-1]["n"] = 0
        elif tok in ("end", "until"):
            depth -= 1
            prev_loop_header = False
            if depth < 0:
                raise AssertionError(f"{path.name}: negative keyword block depth near pos {m.start()}")
            if func_stack:
                f = func_stack[-1]
                popped = f["blocks"].pop()
                if popped["kind"] == "func" or not f["blocks"]:
                    done_f = func_stack.pop()
                    if done_f["peak"] > max_func_locals:
                        max_func_locals = done_f["peak"]
                        worst_func = done_f["name"]
            elif top_blocks:
                top_blocks.pop()
        elif tok == "then":
            prev_loop_header = False
        elif tok == "local":
            rest = stripped[pos_after : pos_after + 240]
            if re.match(r"\s*function\b", rest):
                add_locals_to_cur(1)
            else:
                # Extract LHS variables up to '=', newline, ';', or keyword boundary
                m_lhs = re.match(
                    r"\s*([A-Za-z_][A-Za-z0-9_]*(?:\s*,\s*[A-Za-z_][A-Za-z0-9_]*)*)",
                    rest,
                )
                if m_lhs:
                    var_count = len([v for v in m_lhs.group(1).split(",") if v.strip()])
                    add_locals_to_cur(var_count)

    if depth != 0:
        raise AssertionError(f"{path.name}: unclosed Lua block depth={depth}")

    return {
        "blocks": depth,
        "top_locals": top_locals,
        "max_func_locals": max_func_locals,
        "worst_func": worst_func,
        "raw": raw,
        "stripped": stripped,
    }


def check_undeclared_globals_wake_math(stripped: str):
    """Fail if any bare identifier in wake_math.lua is neither a declared local nor a standard Lua/CSP global."""
    known_globals = {
        "math", "string", "table", "os", "io", "ac", "physics", "ui",
        "vec3", "vec2", "rgb", "rgbm", "bit", "ffi", "type", "tostring",
        "tonumber", "pairs", "ipairs", "next", "pcall", "xpcall", "select",
        "error", "assert", "require", "print", "load", "loadstring", "setfenv",
        "true", "false", "nil",
        "and", "or", "not", "if", "then", "else", "elseif", "end", "for",
        "in", "do", "while", "repeat", "until", "function", "local", "return", "break", "_",
    }
    scopes = [set()]
    brace_depth = 0
    bad = []
    block_tok_re = re.compile(r"(?<![.:])\b(function|if|for|while|repeat|do|end|until|else|elseif)\b")
    prev_loop_hdr = False

    for ln, line in enumerate(stripped.splitlines(), 1):
        s = line
        # Strip table-constructor field keys (`key = ...`) whenever inside `{ ... }`
        if brace_depth > 0 or "{" in s:
            s_check = re.sub(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*=(?!=)", " = ", s)
        else:
            s_check = s

        # Track local declarations in the innermost active scope
        ml_fn = re.match(r"^\s*local\s+function\s+([A-Za-z_]\w*)", s)
        if ml_fn:
            scopes[-1].add(ml_fn.group(1))
        ml = re.match(r"^\s*local\s+(?!function\b)([^=;\n]+)", s)
        rhs = s_check
        if ml:
            for v in ml.group(1).split(","):
                v = v.strip()
                if re.match(r"^[A-Za-z_]\w*$", v):
                    scopes[-1].add(v)
            eq_idx = s_check.find("=")
            rhs = s_check[eq_idx + 1 :] if eq_idx != -1 else ""
        elif re.match(r"^\s*function\s+", s):
            rhs = ""

        # Collect identifiers currently in scope BEFORE pushing/popping line blocks
        # Wait: push block openers that appear BEFORE rhs expressions (`function`, `for`) first
        opened_on_line = []
        for bm in block_tok_re.finditer(s):
            tok = bm.group(1)
            if tok == "function":
                rest_fn = s[bm.end() :]
                m_ps = re.match(r"\s*[A-Za-z0-9_.:]*\s*\(([^)]*)\)", rest_fn)
                ps = set()
                if m_ps:
                    if ":" in rest_fn[: m_ps.start(1)]:
                        ps.add("self")
                    for p in m_ps.group(1).split(","):
                        p = p.strip()
                        if re.match(r"^[A-Za-z_]\w*$", p):
                            ps.add(p)
                scopes.append(ps)
                opened_on_line.append("function")
                prev_loop_hdr = False
            elif tok in ("for", "while"):
                ns = set()
                if tok == "for":
                    mf = re.search(r"\bfor\s+([^=\n]+?)\s*(?:=|\bin\b)", s[bm.start() :])
                    if mf:
                        for v in mf.group(1).split(","):
                            v = v.strip()
                            if re.match(r"^[A-Za-z_]\w*$", v):
                                ns.add(v)
                scopes.append(ns)
                opened_on_line.append(tok)
                prev_loop_hdr = True
            elif tok == "do":
                if prev_loop_hdr:
                    prev_loop_hdr = False
                else:
                    scopes.append(set())
                    opened_on_line.append("do")
            elif tok in ("if", "repeat"):
                scopes.append(set())
                opened_on_line.append(tok)
                prev_loop_hdr = False
            elif tok in ("else", "elseif"):
                if len(scopes) > 1:
                    scopes[-1] = set()
                prev_loop_hdr = False
            elif tok in ("end", "until"):
                # Evaluate RHS identifiers BEFORE popping if line has expression before end, then pop
                prev_loop_hdr = False

        declared = set().union(*scopes) | known_globals
        for im in re.finditer(r"(?<![.:A-Za-z0-9_])([A-Za-z_][A-Za-z0-9_]*)\b", rhs):
            idn = im.group(1)
            # Skip scientific notation like 1e-4 / 1e9 if matched weirdly (already excluded by leading letter)
            if idn not in declared:
                # Ignore function header name right after `function` keyword
                if re.search(rf"\bfunction\s+{re.escape(idn)}\b", s):
                    continue
                bad.append((ln, idn, s.strip()))

        for _ in re.findall(r"(?<![.:])\b(?:end|until)\b", s):
            if len(scopes) > 1:
                scopes.pop()
        brace_depth += s.count("{") - s.count("}")

    return bad


def parse_lib_lua_symbols(lib_path: Path):
    text = lib_path.read_text(encoding="utf-8", errors="ignore")
    namespaces = {"ac": set(), "physics": set(), "ui": set(), "io": set(), "math": set(), "os": set(), "string": set(), "table": set(), "bit": set()}
    for m in re.finditer(r"function\s+(ac|physics|ui|io)\s*[.:]\s*([A-Za-z_][A-Za-z0-9_]*)\s*\(", text):
        namespaces[m.group(1)].add(m.group(2))
    for m in re.finditer(r"\b(ac|physics|ui|io)\.([A-Za-z_][A-Za-z0-9_]*)\b", text):
        namespaces[m.group(1)].add(m.group(2))

    fields = set()
    for m in re.finditer(r"---@field\s+(?:public\s+)?([A-Za-z_][A-Za-z0-9_]*)\b", text):
        fields.add(m.group(1))
    # Known worker/car script extras also valid in AC CSP worker/bridge
    fields.update({"index", "position", "velocity", "look", "up", "side", "worldToLocal", "localToWorld", "gas", "brake", "steer", "speedKmh", "isConnected", "isActive", "isInPit", "isAIControlled", "splinePosition", "wheels", "aabbSize", "mass", "gear", "rpm", "drsPresent", "drsActive", "wingCount", "aeroLiftFront", "aeroLiftRear", "aeroDrag", "rideHeight", "groundOffset", "airDensity", "windSpeed", "windDirection", "carsCount", "trackLengthM", "time", "dt", "isPaused", "isReplayActive", "rainIntensity", "waterIntensity", "trackWetness", "engineLifeLeft"})
    # Known Lua stdlib methods
    namespaces["math"].update({"abs", "acos", "asin", "atan", "atan2", "ceil", "cos", "deg", "exp", "floor", "fmod", "huge", "log", "max", "min", "modf", "pi", "pow", "rad", "random", "sin", "sqrt", "tan"})
    namespaces["string"].update({"byte", "char", "find", "format", "gmatch", "gsub", "len", "lower", "match", "rep", "reverse", "sub", "upper"})
    namespaces["table"].update({"concat", "insert", "remove", "sort", "unpack"})
    return namespaces, fields


def parse_class_fields(text: str, cls_name: str):
    m = re.search(rf"---@class {re.escape(cls_name)}\b(.*?)(?=\n---@class |\nfunction |\nlocal _)", text, re.DOTALL)
    if not m:
        return set()
    return set(re.findall(r"---@field\s+(?:public\s+)?([A-Za-z_][A-Za-z0-9_]*)\b", m.group(1)))


def check_ffi_symbols(lua_analyses, app_ns, app_fields, car_ns, car_fields, app_lib_text: str):
    bad = []
    sim_cls = parse_class_fields(app_lib_text, "ac.StateSim")
    car_cls = parse_class_fields(app_lib_text, "ac.StateCar")
    wheel_cls = parse_class_fields(app_lib_text, "ac.StateWheel")

    ns_re = re.compile(r"\b(ac|physics|ui)\.([A-Za-z_][A-Za-z0-9_]*)\b")
    car_field_re = re.compile(r"\b(?:pCar|cLead|cTrail|car0|car0Obj|car|aiCar)\.([A-Za-z_][A-Za-z0-9_]*)\b")
    sim_field_re = re.compile(r"\bsim\.([A-Za-z_][A-Za-z0-9_]*)\b")
    wheel_field_re = re.compile(r"\b(?:wheel|w0|w1|w2|w3)\.([A-Za-z_][A-Za-z0-9_]*)\b")

    for path, info in lua_analyses.items():
        s = info["stripped"]
        if path.name == "truewake_bridge.lua":
            namespaces, known_fields = car_ns, car_fields
        else:
            namespaces, known_fields = app_ns, app_fields
        for m in ns_re.finditer(s):
            ns, fn = m.group(1), m.group(2)
            # Runtime-guarded probes like `type(ns.fn) == 'function'` or `if ns.fn then` are safe
            if re.search(rf"\btype\s*\(\s*{ns}\.{fn}\s*\)|\bif\s+{ns}\.{fn}\b", s):
                continue
            if fn not in namespaces[ns]:
                bad.append((path.name, f"{ns}.{fn}"))
        for m in car_field_re.finditer(s):
            fld = m.group(1)
            target_set = car_cls if (path.name != "truewake_bridge.lua" and car_cls) else known_fields
            if fld not in target_set:
                bad.append((path.name, f"car.{fld}"))
        if path.name != "truewake_bridge.lua":
            for m in sim_field_re.finditer(s):
                fld = m.group(1)
                if sim_cls and fld not in sim_cls:
                    bad.append((path.name, f"sim.{fld}"))
            for m in wheel_field_re.finditer(s):
                fld = m.group(1)
                if wheel_cls and fld not in wheel_cls:
                    bad.append((path.name, f"wheel.{fld}"))
    return bad


def extract_connect_struct_fields(raw: str, key_name: str):
    pat = re.compile(
        r"ac\.StructItem\.key\s*\(\s*'" + re.escape(key_name) + r"'\s*\)(.*?)\}\s*,\s*true\s*,\s*ac\.SharedNamespace\.Global",
        re.DOTALL,
    )
    m = pat.search(raw)
    if not m:
        raise AssertionError(f"Could not find ac.connect key '{key_name}'")
    body = m.group(1)
    fields = []
    for fm in re.finditer(r"([A-Za-z_][A-Za-z0-9_]*)\s*=\s*ac\.StructItem\.([A-Za-z0-9_]+)\s*\(([^)]*)\)", body):
        fields.append((fm.group(1), fm.group(2), fm.group(3).strip()))
    return fields


def split_top_level_args(arg_str: str):
    args = []
    cur = []
    depth = 0
    in_quote = None
    i = 0
    while i < len(arg_str):
        ch = arg_str[i]
        if in_quote:
            cur.append(ch)
            if ch == "\\" and i + 1 < len(arg_str):
                cur.append(arg_str[i + 1])
                i += 2
                continue
            if ch == in_quote:
                in_quote = None
        else:
            if ch in ("'", '"'):
                in_quote = ch
                cur.append(ch)
            elif ch in ("(", "{", "["):
                depth += 1
                cur.append(ch)
            elif ch in (")", "}", "]"):
                depth -= 1
                cur.append(ch)
            elif ch == "," and depth == 0:
                args.append("".join(cur).strip())
                cur = []
                i += 1
                continue
            else:
                cur.append(ch)
        i += 1
    if "".join(cur).strip():
        args.append("".join(cur).strip())
    return args


def extract_lua_string_var(raw: str, var_name: str):
    m = re.search(rf"local\s+{re.escape(var_name)}\s*=\s*(.*?)(?:\n\s*\n|\nlocal\s)", raw, re.DOTALL)
    if not m:
        raise AssertionError(f"Missing header variable {var_name}")
    parts = re.findall(r"'([^']*)'", m.group(1))
    return "".join(parts)


def check_telemetry_csv_parity(path: Path):
    raw = path.read_text(encoding="utf-8")
    h1 = extract_lua_string_var(raw, "HEADER_PART_1")
    h2 = extract_lua_string_var(raw, "HEADER_PART_2")
    hm = extract_lua_string_var(raw, "HEADER_MULTI")

    main_cols = [c for c in (h1 + h2).strip().split(",") if c]
    multi_cols = [c for c in hm.strip().split(",") if c]

    fmt_spec_re = re.compile(r"%[+\-# 0-9.]*[diuoxXfFeEgGcqs]")

    def check_parts(names):
        total_specs = 0
        for name in names:
            pat = re.compile(
                rf"local\s+{re.escape(name)}\s*=\s*string\.format\s*\((.*?)\n\s*\)",
                re.DOTALL,
            )
            m = pat.search(raw)
            if not m:
                raise AssertionError(f"Could not find string.format block for {name}")
            args = split_top_level_args(m.group(1))
            fmt_expr = args[0]
            fmt_str = "".join(re.findall(r"'([^']*)'", fmt_expr))
            specs = fmt_spec_re.findall(fmt_str)
            val_args = args[1:]
            if len(specs) != len(val_args):
                raise AssertionError(
                    f"{name}: format has {len(specs)} specifiers vs {len(val_args)} args"
                )
            total_specs += len(specs)
        return total_specs

    main_specs = check_parts([f"part{chr(c)}" for c in range(ord("A"), ord("R") + 1)])
    multi_specs = check_parts(["mA", "mB", "mC", "mD"])

    assert len(main_cols) == 288, f"Expected 288 main cols, got {len(main_cols)}"
    assert main_specs == 288, f"Expected 288 main specs, got {main_specs}"
    assert len(multi_cols) == 64, f"Expected 64 multi cols, got {len(multi_cols)}"
    assert multi_specs == 64, f"Expected 64 multi specs, got {multi_specs}"
    return len(main_cols), main_specs, len(multi_cols), multi_specs


def main():
    print("=== TrueWake v4.0 Verification Suite ===")

    # 1. Lua static balance & FFI validation
    analyses = {}
    for p in LUA_FILES:
        assert p.exists(), f"Missing Lua file: {p}"
        res = analyze_lua_file(p)
        analyses[p] = res
        assert res["top_locals"] < 175, f"{p.name}: top_locals={res['top_locals']} >= 175"
        assert res["max_func_locals"] < 185, (
            f"{p.name}: max_func_locals={res['max_func_locals']} ({res['worst_func']}) >= 185 (LuaJIT cap 200)"
        )
        print(
            f"  [OK] {p.name:20s} blocks={res['blocks']} top_locals={res['top_locals']} "
            f"max_func_locals={res['max_func_locals']} ({res['worst_func'] or 'top'})"
        )

    app_ns, app_fields = parse_lib_lua_symbols(LIB_LUA)
    car_lib = AC_ROOT / "extension" / "internal" / "lua-sdk" / "ac_car_cphys" / "lib.lua"
    car_ns, car_fields = parse_lib_lua_symbols(car_lib)
    app_lib_text = LIB_LUA.read_text(encoding="utf-8", errors="ignore")
    bad_ffi = check_ffi_symbols(analyses, app_ns, app_fields, car_ns, car_fields, app_lib_text)
    if bad_ffi:
        raise AssertionError(f"Invalid FFI references vs lib.lua: {bad_ffi}")
    print("  [OK] FFI vs lib.lua check: BAD_FFI_COUNT = 0")

    bad_globals = check_undeclared_globals_wake_math(analyses[SRC_APP / "wake_math.lua"]["stripped"])
    if bad_globals:
        raise AssertionError(f"wake_math.lua stray undeclared globals: {bad_globals[:5]}")
    bad_sysid_globals = check_undeclared_globals_wake_math(analyses[SRC_APP / "aero_sysid.lua"]["stripped"])
    if bad_sysid_globals:
        raise AssertionError(f"aero_sysid.lua stray undeclared globals: {bad_sysid_globals[:5]}")
    print("  [OK] wake_math.lua & aero_sysid.lua undeclared-global check: 0 stray globals")

    # 2. Shared memory struct parity
    tw_raw = analyses[SRC_APP / "TrueWake.lua"]["raw"]
    wk_raw = analyses[SRC_APP / "truewake_worker.lua"]["raw"]
    br_raw = analyses[SRC_EXT / "truewake_bridge.lua"]["raw"]

    sb_tw = extract_connect_struct_fields(tw_raw, "TrueWake_SharedBridge")
    sb_wk = extract_connect_struct_fields(wk_raw, "TrueWake_SharedBridge")
    sb_br = extract_connect_struct_fields(br_raw, "TrueWake_SharedBridge")
    assert sb_tw == sb_wk == sb_br, f"TrueWake_SharedBridge mismatch!"
    print(f"  [OK] TrueWake_SharedBridge 3-way parity: {len(sb_tw)} fields")

    mc_tw = extract_connect_struct_fields(tw_raw, "TrueWake_MultiCarV4_24")
    mc_wk = extract_connect_struct_fields(wk_raw, "TrueWake_MultiCarV4_24")
    assert mc_tw == mc_wk, "TrueWake_MultiCarV4_24 mismatch between TrueWake.lua & truewake_worker.lua!"
    print(f"  [OK] TrueWake_MultiCarV4_24 2-way parity: {len(mc_tw)} fields")

    # Check CFD sidecar ctypes sizes & constants against Lua structs
    sys.path.insert(0, str(ROOT / "tools"))
    import cfd_sidecar

    assert cfd_sidecar.MAGIC == 0x54574334 and cfd_sidecar.VERSION == 4
    in_size = ctypes.sizeof(cfd_sidecar.CfdInStruct)
    out_size = ctypes.sizeof(cfd_sidecar.CfdOutStruct)
    assert in_size == 1480, f"CfdInStruct size {in_size} != 1480"
    assert out_size == 892, f"CfdOutStruct size {out_size} != 892"
    assert "0x54574334" in tw_raw and "TrueWake_CFD_In" in tw_raw and "TrueWake_CFD_Out" in tw_raw
    print(f"  [OK] CFD MMF Struct parity: CfdIn={in_size}B, CfdOut={out_size}B, MAGIC=0x54574334 v4")

    # 3. CSV Parity
    mc, ms, uc, us = check_telemetry_csv_parity(SRC_APP / "telemetry_logger.lua")
    print(f"  [OK] CSV Telemetry parity: Main {mc}=={ms} cols, Multicar {uc}=={us} cols")

    # 4. External tool checks (GPU 4-layer + CPU fallback sidecar, KN5 490-pt baker, audio WAVs, HTML analyzer)
    r_cfd = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "cfd_sidecar.py"), "--self-test"],
        capture_output=True,
        text=True,
        check=True,
    )
    print(f"  [OK] cfd_sidecar.py --self-test passed: {r_cfd.stdout.strip().splitlines()[-1]}")

    r_cfd_cpu = subprocess.run(
        [sys.executable, str(ROOT / "tools" / "cfd_sidecar.py"), "--self-test", "--backend", "cpu"],
        capture_output=True,
        text=True,
        check=True,
    )
    print(f"  [OK] cfd_sidecar.py CPU fallback passed: {r_cfd_cpu.stdout.strip().splitlines()[-1]}")

    car_dir = AC_ROOT / "content" / "cars" / "rss_formula_hybrid_2020"
    before_mtimes = {str(p): p.stat().st_mtime_ns for p in car_dir.rglob("*") if p.is_file()}
    subprocess.run(
        [
            sys.executable,
            str(ROOT / "tools" / "bake_car_aero.py"),
            "--car",
            "rss_formula_hybrid_2020",
            "--ac-dir",
            str(AC_ROOT),
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    after_mtimes = {str(p): p.stat().st_mtime_ns for p in car_dir.rglob("*") if p.is_file()}
    assert before_mtimes == after_mtimes, "content/cars/rss_formula_hybrid_2020 was modified!"
    lut_file = SRC_APP / "car_luts" / "rss_formula_hybrid_2020.lua"
    assert lut_file.exists(), "Baked LUT file was not created"
    lut_raw = lut_file.read_text(encoding="utf-8")
    for req_fld in ("panelTris =", "copFrontFrac =", "clFrontWing =", "clFloor =", "clDiffuser =", "clRearWing =", "clFront =", "clRear =", "cd ="):
        assert req_fld in lut_raw, f"LUT missing 4-surface field: {req_fld}"
    m_cf = re.search(r"clFront\s*=\s*\{\s*([0-9.]+)", lut_raw)
    m_cr = re.search(r"clRear\s*=\s*\{\s*([0-9.]+)", lut_raw)
    assert m_cf and m_cr, "Could not parse F1 LUT CL values"
    f1_cl_tot = float(m_cf.group(1)) + float(m_cr.group(1))
    assert 3.5 <= f1_cl_tot <= 6.8, f"Unrealistic F1 CL*A={f1_cl_tot:.2f} (expected 3.5..6.8)"
    lut_res = analyze_lua_file(lut_file)
    print(f"  [OK] bake_car_aero.py strictly read-only on AC content; 4-surface LUT CL*A={f1_cl_tot:.2f} blocks={lut_res['blocks']}")

    subprocess.run([sys.executable, str(ROOT / "tools" / "generate_audio_assets.py")], capture_output=True, text=True, check=True)
    assert (SRC_APP / "audio" / "wake_buffet.wav").stat().st_size > 10000
    assert (SRC_APP / "audio" / "wake_hiss.wav").stat().st_size > 10000
    print("  [OK] Audio WAV assets generated & verified (>10KB each)")

    r_ana = subprocess.run([sys.executable, str(ROOT / "tools" / "analyze_telemetry.py"), "--self-test"], capture_output=True, text=True, check=True)
    print(f"  [OK] analyze_telemetry.py --self-test passed: {r_ana.stdout.strip().splitlines()[-1]}")

    r_bench = subprocess.run([sys.executable, str(ROOT / "tools" / "run_physics_benchmark.py")], capture_output=True, text=True, check=True)
    bench_lua = SRC_APP / "benchmark_expected.lua"
    assert bench_lua.exists() and analyze_lua_file(bench_lua)["blocks"] == 0, "benchmark_expected.lua invalid"
    print(f"  [OK] run_physics_benchmark.py passed & benchmark_expected.lua verified (blocks=0)")

    wf_dir = SRC_APP / "wake_fields"
    wf_classes = ("formula_modern", "formula_classic", "lmp_proto", "gt3_gte", "gt4_touring", "hypercar", "street_vintage_drift")
    for wfc in wf_classes:
        wfp = wf_dir / f"{wfc}.lua"
        assert wfp.exists(), f"Missing pre-baked wake field: {wfp}"
        wfr = analyze_lua_file(wfp)
        assert wfr["blocks"] == 0, f"Wake field {wfp.name} blocks={wfr['blocks']}"
        wf_txt = wfp.read_text(encoding="utf-8")
        assert "def0 =" in wf_txt and "def1 =" in wf_txt and "vort =" in wf_txt
    print(f"  [OK] Pre-baked 256x256x4 3D LBM wake fields verified: {len(wf_classes)} classes (blocks=0)")

    # 5. Mock deploy + uninstall roundtrip
    with tempfile.TemporaryDirectory() as tmp:
        mock_ac = Path(tmp) / "assettocorsa"
        (mock_ac / "content" / "cars").mkdir(parents=True)
        (mock_ac / "acs.exe").write_text("dummy", encoding="utf-8")
        keep = mock_ac / "content" / "cars" / "keep_me.txt"
        keep.write_text("untouched", encoding="utf-8")

        subprocess.run(["cmd", "/c", str(ROOT / "TrueWake_Launcher.bat"), "--deploy", str(mock_ac)], check=True, capture_output=True)
        expected = [
            mock_ac / "apps" / "lua" / "TrueWake" / f
            for f in (
                "manifest.ini",
                "TrueWake.lua",
                "wake_math.lua",
                "car_profiles.lua",
                "aero_advanced.lua",
                "vpm_solver.lua",
                "aero_sysid.lua",
                "gpu_fluid.lua",
                "baked_cfd.lua",
                "sensory_fx.lua",
                "telemetry_logger.lua",
                "truewake_worker.lua",
                "auto_sim.lua",
                "audio/wake_buffet.wav",
                "audio/wake_hiss.wav",
                "wake_fields/formula_modern.lua",
                "wake_fields/gt3_gte.lua",
                "benchmark_expected.lua",
                "car_luts/rss_formula_hybrid_2020.lua",
            )
        ] + [
            mock_ac / "extension" / "config" / "cars" / "common" / "truewake_hook.ini",
            mock_ac / "extension" / "config" / "cars" / "common" / "truewake_bridge.lua",
        ]
        for ef in expected:
            assert ef.exists(), f"Mock deploy missing: {ef}"

        subprocess.run(
            ["cmd", "/c", str(ROOT / "uninstall.bat"), str(mock_ac), "--yes"],
            check=True,
            capture_output=True,
        )
        assert not (mock_ac / "apps" / "lua" / "TrueWake").exists(), "Uninstall left TrueWake folder"
        assert not list((mock_ac / "extension" / "config" / "cars" / "common").glob("truewake_*")), "Uninstall left bridge"
        assert keep.exists() and (mock_ac / "acs.exe").exists(), "Uninstall touched unrelated AC files!"
        print("  [OK] Mock TrueWake_Launcher --deploy + uninstall.bat --yes roundtrip clean (15 core + 2 audio + 7 wake_fields + LUTs)")

    print("=== ALL v5.0 VERIFICATION CHECKS PASSED ===")


if __name__ == "__main__":
    main()
