# shell MCP server

Gives Claude Code the Zephyr shell of the attached board over its serial port
(ST-LINK VCP), kept open for the session: a reader thread stores every line
the target sends (sequence number, host time, kind: out / echo / stream / log)
in a 50000-line ring and in `build/shell_mcp/shell-<time>.log`, so
asynchronous output (`cloop stream`, Zephyr logs, faults) is not lost between
tool calls.

- `server.py`: MCP tools (`mcp<2`, `pyserial`, declared inline for `uv`)
- `zsh.py`: command-line client (open, command, close) and the shared parsing

Registered for this repository in `/.mcp.json`; usage guidance for Claude is
the `zephyr-shell` skill in `/.claude/skills/zephyr-shell/SKILL.md`.

## Requirements

- `uv` (dependencies are installed on first start); `pyserial` for `zsh.py`
- Only one program may hold the port: close PuTTY / STM32CubeMonitor serial
  nodes, or call `shell_disconnect` before using another terminal. The port is
  opened on the first tool call, not when Claude Code starts.

## Environment

| variable | default | meaning |
|---|---|---|
| `ZSH_PORT` | first debug-probe VCP | serial port (e.g. `COM5`) |
| `ZSH_BAUD` | 115200 | baud rate (server) |

## Manual run

```
uv run --script scripts/shell_mcp/server.py
python scripts/shell_mcp/zsh.py --help
```
