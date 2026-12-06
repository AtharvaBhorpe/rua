"""The MCP server's protocol, without a harness: the handshake, the tool list, a newer client's probe, a tool error."""
import json
import subprocess
import sys


def test_handshake_tools_and_errors():
    msgs = [{"jsonrpc": "2.0", "id": 1, "method": "server/discover", "params": {}},   # a 2026 client's probe
            {"jsonrpc": "2.0", "id": 2, "method": "initialize", "params": {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "t"}}},
            {"jsonrpc": "2.0", "method": "notifications/initialized"},
            {"jsonrpc": "2.0", "id": 3, "method": "tools/list"},
            {"jsonrpc": "2.0", "id": 4, "method": "tools/call", "params": {"name": "nope", "arguments": {}}}]
    p = subprocess.run([sys.executable, "-m", "rua_agent.mcp_server"], input="".join(json.dumps(m) + "\n" for m in msgs),
                       capture_output=True, text=True, timeout=60, check=False)
    r = {m["id"]: m for m in map(json.loads, p.stdout.splitlines())}
    assert r[1]["error"]["code"] == -32601                  # not a modern server: the client falls back to initialize
    assert r[2]["result"]["protocolVersion"] == "2025-06-18" and "tools" in r[2]["result"]["capabilities"]
    names = {t["name"] for t in r[3]["result"]["tools"]}
    assert {"move", "pick", "place", "stop", "cell_state"} <= names
    assert all(t["inputSchema"]["type"] == "object" for t in r[3]["result"]["tools"])
    assert "error" in r[4]                                  # an unknown tool is a protocol error
