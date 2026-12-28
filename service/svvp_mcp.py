#!/usr/bin/env python3
"""Zero-dependency MCP (Model Context Protocol) JSON-RPC 2.0 stdio server for SVVP.

Exposes formal typed MCP tools backed by `svvp_client.py` and `svvp-ctl`:
  - svvp_health, svvp_status, svvp_caps
  - svvp_compile, svvp_run_dir, svvp_sim, svvp_inspect, svvp_batch
  - svvp_readback, svvp_reload, svvp_recover
  - svvp_verify, svvp_bench
"""

from __future__ import annotations

import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

SERVICE_DIR = Path(__file__).resolve().parent
SVVP_ROOT = SERVICE_DIR.parent
sys.path.insert(0, str(SERVICE_DIR))

import svvp_client  # noqa: E402
from svvpd import PROTOCOL_SCHEMA_VERSION  # noqa: E402

SERVER_NAME = "svvp-mcp"
SERVER_VERSION = "0.6.0"
PROTOCOL_VERSION = "2024-11-05"
DEFAULT_SERVER = "http://127.0.0.1:8787"


def _load_svvp_ctl_module() -> Any:
    ctl_path = SERVICE_DIR / "svvp-ctl"
    loader = importlib.machinery.SourceFileLoader("svvp_ctl_mod", str(ctl_path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    assert spec is not None
    mod = importlib.util.module_from_spec(spec)
    loader.exec_module(mod)
    return mod


def _origin(url: str) -> Tuple[str, str, Optional[int]]:
    p = urlparse(svvp_client.normalize_url(url))
    return (p.scheme.lower(), (p.hostname or "").lower(), p.port)


def _allowed_auth_origins() -> List[Tuple[str, str, Optional[int]]]:
    origins: List[Tuple[str, str, Optional[int]]] = []
    for u in svvp_client.resolve_servers():
        origins.append(_origin(u))
    origins.append(_origin(DEFAULT_SERVER))
    return origins


def _client_for_server(server: str) -> svvp_client.SvvpClient:
    """Only attach SVVP_AUTH_TOKEN when talking to a configured server origin."""
    orig = _origin(server)
    allow_token = (orig in _allowed_auth_origins()) or (orig[1] in ("127.0.0.1", "localhost", "::1"))
    token = os.environ.get("SVVP_AUTH_TOKEN") if allow_token else ""
    return svvp_client.SvvpClient(auth_token=token)


def _result_is_error(res: Any) -> bool:
    if not isinstance(res, dict):
        return False
    if res.get("status") in ("error", "partial_failure", "faulted"):
        return True
    if int(res.get("returncode", 0) or 0) != 0:
        return True
    if res.get("verification_status") == "failed":
        return True
    if res.get("all_verified") is False:
        return True
    if int(res.get("failed", 0) or 0) > 0:
        return True
    if int(res.get("total_mismatches", 0) or 0) > 0 or int(res.get("total_traps", 0) or 0) > 0:
        return True
    return False


def _resolve_server(arguments: Dict[str, Any]) -> str:
    if arguments.get("server"):
        return svvp_client.normalize_url(str(arguments["server"]))
    srvs = svvp_client.resolve_servers()
    return srvs[0] if srvs else DEFAULT_SERVER


TOOLS: List[Dict[str, Any]] = [
    {
        "name": "svvp_health",
        "description": "Query GET /health on a live or mock SVVP daemon.",
        "inputSchema": {
            "type": "object",
            "properties": {"server": {"type": "string", "description": "SVVP server URL (default: $SVVP_URL or http://127.0.0.1:8787)"}},
        },
    },
    {
        "name": "svvp_status",
        "description": "Query GET /status (health, cache usage, and board capabilities).",
        "inputSchema": {"type": "object", "properties": {"server": {"type": "string"}}},
    },
    {
        "name": "svvp_caps",
        "description": "Query GET /capabilities (grid, IMEM depth, cmd channels, DDR portal, clock MHz, hardware descriptor).",
        "inputSchema": {"type": "object", "properties": {"server": {"type": "string"}}},
    },
    {
        "name": "svvp_compile",
        "description": "Compile Verilog file(s) with svvp-cc into an SVVP fixture directory.",
        "inputSchema": {
            "type": "object",
            "required": ["verilog_files", "top", "out_dir"],
            "properties": {
                "verilog_files": {"type": "array", "items": {"type": "string"}},
                "top": {"type": "string"},
                "out_dir": {"type": "string"},
                "target": {"type": "string", "default": "rfsoc4x2"},
                "cycles": {"type": "integer", "default": 64},
                "four_state": {"type": "boolean", "default": False},
                "verify": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "svvp_inspect",
        "description": "Inspect a local fixture directory or a cached program hash on the SVVP daemon.",
        "inputSchema": {
            "type": "object",
            "required": ["target"],
            "properties": {
                "target": {"type": "string", "description": "Local fixture directory path or cached program hash"},
                "server": {"type": "string"},
            },
        },
    },
    {
        "name": "svvp_run_dir",
        "description": "Upload (if uncached) and execute a compiled svvp-cc fixture directory.",
        "inputSchema": {
            "type": "object",
            "required": ["prog_dir"],
            "properties": {
                "prog_dir": {"type": "string"},
                "server": {"type": "string"},
                "repeat": {"type": "integer", "default": 1},
                "verify": {"type": "boolean", "default": True},
                "clear_mem": {"type": "boolean", "default": True},
                "force_reload_imem": {"type": "boolean", "default": False},
                "fresh_overlay": {"type": "boolean", "default": False},
                "cycles": {"type": "integer"},
            },
        },
    },
    {
        "name": "svvp_batch",
        "description": "Execute multiple compiled fixture directories in a single POST /batch round-trip.",
        "inputSchema": {
            "type": "object",
            "required": ["prog_dirs"],
            "properties": {
                "prog_dirs": {"type": "array", "items": {"type": "string"}},
                "server": {"type": "string"},
                "verify": {"type": "boolean", "default": True},
                "fresh_overlay": {"type": "boolean", "default": False},
                "stop_on_error": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "svvp_sim",
        "description": "Compile Verilog file(s) via svvp-cc and execute/verify on SVVP hardware.",
        "inputSchema": {
            "type": "object",
            "required": ["verilog_files", "top", "cycles"],
            "properties": {
                "verilog_files": {"type": "array", "items": {"type": "string"}},
                "top": {"type": "string"},
                "cycles": {"type": "integer"},
                "four_state": {"type": "boolean", "default": False},
                "instances": {"type": "integer", "default": 1},
                "vcd_out": {"type": "string"},
                "repeat": {"type": "integer", "default": 1},
                "server": {"type": "string"},
            },
        },
    },
    {
        "name": "svvp_readback",
        "description": "Read RF or SHMEM words from a specific SVVP torus lane via POST /readback.",
        "inputSchema": {
            "type": "object",
            "required": ["addrs"],
            "properties": {
                "lane": {"type": "integer", "default": 0},
                "kind": {"type": "string", "enum": ["rf", "shmem"], "default": "rf"},
                "addrs": {"type": "array", "items": {"type": "integer"}},
                "server": {"type": "string"},
            },
        },
    },
    {
        "name": "svvp_reload",
        "description": "Hot-swap the board bitstream via POST /reload without restarting systemd.",
        "inputSchema": {
            "type": "object",
            "required": ["bitstream"],
            "properties": {
                "bitstream": {"type": "string"},
                "hwh": {"type": "string"},
                "server": {"type": "string"},
            },
        },
    },
    {
        "name": "svvp_recover",
        "description": "Run controlled DMA reset and CMD_PING recertification on a FAULTED board via POST /recover.",
        "inputSchema": {"type": "object", "properties": {"server": {"type": "string"}}},
    },
    {
        "name": "svvp_verify",
        "description": "Run the open-source SVVP silicon verification suite (resident, 4-state, and active DDR portal).",
        "inputSchema": {
            "type": "object",
            "properties": {
                "server": {"type": "string"},
                "repeat": {"type": "integer", "default": 2},
                "fresh_overlay": {"type": "boolean", "default": False},
            },
        },
    },
    {
        "name": "svvp_bench",
        "description": "Run open-source silicon benchmarks via bench/run_open_bench.py --silicon.",
        "inputSchema": {
            "type": "object",
            "properties": {
                "server": {"type": "string"},
                "only": {"type": "array", "items": {"type": "string"}},
                "baseline_json": {"type": "string"},
            },
        },
    },
]


def call_tool(name: str, arguments: Dict[str, Any]) -> Any:
    server = _resolve_server(arguments)
    cli = _client_for_server(server)

    if name == "svvp_health":
        return cli.health(server)
    if name == "svvp_status":
        return cli.status(server)
    if name == "svvp_caps":
        return cli.capabilities(server)
    if name == "svvp_compile":
        return svvp_client.compile_verilog(
            [Path(p) for p in arguments["verilog_files"]],
            top=str(arguments["top"]),
            out_dir=Path(arguments["out_dir"]),
            target=str(arguments.get("target", "rfsoc4x2")),
            cycles=int(arguments.get("cycles", 64)),
            four_state=bool(arguments.get("four_state", False)),
            verify=bool(arguments.get("verify", False)),
        )
    if name == "svvp_inspect":
        target = str(arguments["target"])
        if Path(target).is_dir():
            return svvp_client.inspect_program_dir(Path(target))
        info = cli.get_program(server, target)
        return info if info is not None else {"cached": False, "program_hash": target}
    if name == "svvp_run_dir":
        return svvp_client.run_program_dir(
            Path(arguments["prog_dir"]),
            servers=[server],
            repeat=int(arguments.get("repeat", 1)),
            verify=bool(arguments.get("verify", True)),
            clear_mem=bool(arguments.get("clear_mem", True)),
            force_reload_imem=bool(arguments.get("force_reload_imem", False)),
            fresh_overlay=bool(arguments.get("fresh_overlay", False)),
            cycles=arguments.get("cycles"),
            client=cli,
        )
    if name == "svvp_batch":
        return svvp_client.run_batch_dirs(
            [Path(p) for p in arguments["prog_dirs"]],
            servers=[server],
            verify=bool(arguments.get("verify", True)),
            fresh_overlay=bool(arguments.get("fresh_overlay", False)),
            stop_on_error=bool(arguments.get("stop_on_error", False)),
            client=cli,
        )
    if name == "svvp_sim":
        vcd = Path(arguments["vcd_out"]) if arguments.get("vcd_out") else None
        return svvp_client.sim_verilog(
            [Path(p) for p in arguments["verilog_files"]],
            top=str(arguments["top"]),
            cycles=int(arguments["cycles"]),
            servers=[server],
            four_state=bool(arguments.get("four_state", False)),
            vcd_out=vcd,
            instances=int(arguments.get("instances", 1)),
            repeat=int(arguments.get("repeat", 1)),
            client=cli,
        )
    if name == "svvp_readback":
        return cli.readback(
            server,
            lane=int(arguments.get("lane", 0)),
            kind=str(arguments.get("kind", "rf")),
            addrs=[int(a) for a in arguments["addrs"]],
        )
    if name == "svvp_reload":
        return cli.reload(server, bitstream=str(arguments["bitstream"]), hwh=arguments.get("hwh"))
    if name == "svvp_recover":
        return cli.recover(server)
    if name == "svvp_verify":
        ctl = _load_svvp_ctl_module()
        return ctl.run_verify(
            server,
            repeat=int(arguments.get("repeat", 2)),
            fresh_overlay=bool(arguments.get("fresh_overlay", False)),
            quiet=True,
        )
    if name == "svvp_bench":
        with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as tf:
            out_path = Path(tf.name)
        try:
            cmd = [
                sys.executable,
                str(SVVP_ROOT / "bench" / "run_open_bench.py"),
                "--silicon",
                "--svvp-url",
                server,
                "--out",
                str(out_path),
            ]
            if arguments.get("only"):
                cmd.extend(["--only", *[str(x) for x in arguments["only"]]])
            if arguments.get("baseline_json"):
                cmd.extend(["--baseline-json", str(arguments["baseline_json"])])
            proc = subprocess.run(cmd, capture_output=True, text=True)
            data = json.loads(out_path.read_text()) if out_path.is_file() and out_path.stat().st_size > 0 else {}
            return {
                "status": "ok" if proc.returncode == 0 else "error",
                "returncode": proc.returncode,
                "board_protocol_schema": PROTOCOL_SCHEMA_VERSION,
                "report": data,
                "error_tail": proc.stderr[-1000:] if proc.returncode != 0 else "",
            }
        finally:
            out_path.unlink(missing_ok=True)
    raise KeyError(f"Unknown MCP tool: {name}")


def handle_message(msg: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    method = msg.get("method")
    msg_id = msg.get("id")
    params = msg.get("params") or {}

    if method == "notifications/initialized":
        return None
    if method == "initialize":
        return {
            "jsonrpc": "2.0",
            "id": msg_id,
            "result": {
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {"tools": {}},
                "serverInfo": {
                    "name": SERVER_NAME,
                    "version": SERVER_VERSION,
                    "boardProtocolSchema": PROTOCOL_SCHEMA_VERSION,
                },
            },
        }
    if method == "ping":
        return {"jsonrpc": "2.0", "id": msg_id, "result": {}}
    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": msg_id, "result": {"tools": TOOLS}}
    if method == "tools/call":
        tool_name = params.get("name", "")
        tool_args = params.get("arguments") or {}
        try:
            res = call_tool(tool_name, tool_args)
            return {
                "jsonrpc": "2.0",
                "id": msg_id,
                "result": {
                    "content": [{"type": "text", "text": json.dumps(res, indent=2)}],
                    "isError": _result_is_error(res),
                },
            }
        except Exception as exc:
            return {
                "jsonrpc": "2.0",
                "id": msg_id,
                "result": {
                    "content": [{"type": "text", "text": json.dumps({"error": str(exc)})}],
                    "isError": True,
                },
            }
    if msg_id is None:
        return None
    return {
        "jsonrpc": "2.0",
        "id": msg_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def _read_message(stdin: Any) -> Tuple[Optional[Dict[str, Any]], bool]:
    line = stdin.readline()
    if not line:
        return None, False
    text = line.decode("utf-8") if isinstance(line, bytes) else line
    stripped = text.strip()
    if not stripped:
        return {}, False
    if stripped.lower().startswith("content-length:"):
        length = int(stripped.split(":", 1)[1].strip())
        while True:
            hdr = stdin.readline()
            if not hdr or (hdr.decode("utf-8") if isinstance(hdr, bytes) else hdr).strip() == "":
                break
        body = stdin.read(length)
        return json.loads(body.decode("utf-8") if isinstance(body, bytes) else body), True
    return json.loads(stripped), False


def _write_message(stdout: Any, msg: Dict[str, Any], use_content_length: bool) -> None:
    raw = json.dumps(msg, separators=(",", ":")).encode("utf-8")
    if use_content_length:
        header = f"Content-Length: {len(raw)}\r\n\r\n".encode("ascii")
        stdout.write(header + raw)
    else:
        stdout.write(raw + b"\n")
    stdout.flush()


def main() -> int:
    stdin = sys.stdin.buffer
    stdout = sys.stdout.buffer
    while True:
        try:
            msg, framed = _read_message(stdin)
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError) as exc:
            _write_message(
                stdout,
                {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": f"Parse error: {exc}"}},
                False,
            )
            continue
        if msg is None:
            return 0
        if not msg:
            continue
        if not isinstance(msg, dict):
            _write_message(
                stdout,
                {"jsonrpc": "2.0", "id": None, "error": {"code": -32600, "message": "Invalid Request: expected object"}},
                framed,
            )
            continue
        resp = handle_message(msg)
        if resp is not None:
            _write_message(stdout, resp, framed)


if __name__ == "__main__":
    raise SystemExit(main())
