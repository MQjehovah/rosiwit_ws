# remote-terminal MCP server

Stdio MCP server for the XZ robot **remote-terminal** platform
(`https://dev.xzrobot.com/terminal`). It wraps the platform's HTTP API so
an agent can reach devices that are only connected through MQTT (no LAN SSH).

- Server: `remote_terminal_mcp.py` (Python 3.8+, standard library only)
- Platform API reference: `C:\Users\mqjeh\Desktop\mqtt_terminal\docs\api.md`
- Already registered globally in OpenCode as `remote-terminal`
  (`C:\Users\mqjeh\.config\opencode\opencode.json`, `protocol: legacy`).

## Tools

| Tool | What it does |
|---|---|
| `devices` | Device list with online state, load, CPU, memory, disk |
| `exec` | Run `/bin/sh -c <command>` on a device; returns code/stdout/stderr; timeout 1–300 s |
| `list_files` | List an absolute directory path on the device |
| `upload` | Upload a local file (max 256 MiB, mode e.g. `0644`) |
| `download` | Download a device file to this machine |
| `logs` | Query collected logs (`q`, `source`, `level`, `limit`) |

Under OpenCode Code Mode the tools are `tools["remote-terminal"].<name>(...)`.

## Environment

| Variable | Default | Meaning |
|---|---|---|
| `RT_BASE` | `https://dev.xzrobot.com/terminal` | API base |
| `RT_PRODUCT` | `XZ-SC50` | Default product id |
| `RT_DEVICE` | `14003AO7` | Default device id (set in the OpenCode entry) |
| `RT_USER` | (空) | 统一登录 `auth.xzrobot.com` 用户名；新平台需要 |
| `RT_PASSWORD` | (空) | 统一登录密码 |

平台已经加了公司统一登录（`auth.xzrobot.com`）：未登录时 API 返回 302→登录页 / 401。
设置了 `RT_USER` / `RT_PASSWORD` 后，服务器会先 `GET /api/devices` 拿到 `tx` + `csrf`，
`POST /login/password` 拿 `sso_sid` / `rt_session` cookie 并保持会话；遇到 401 或
HTML 登录页会重登一次再重试。

## OpenCode configuration

```jsonc
{
  "mcp": {
    "servers": {
      "remote-terminal": {
        "type": "local",
        "command": ["python", "E:/rosiwit_ws/tools/remote_terminal_mcp/remote_terminal_mcp.py"],
        "environment": { "RT_DEVICE": "14003AO7" },
        "protocol": "legacy"
      }
    }
  }
}
```

`protocol: legacy` skips OpenCode's 2026-07-28 discovery probe; this server speaks
the classic `initialize` / `tools/list` / `tools/call` handshake.

## Direct smoke test

```bash
printf '%s\n' \
  '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{}}}' \
  '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"exec","arguments":{"command":"hostname; uptime"}}}' \
  | python remote_terminal_mcp.py
```

Expect one JSON-RPC response line per request; `tools/call` returns
`{"content":[{"type":"text","text":"..."}],"isError":false}`.

## Safety

The platform currently has **no authentication**, and `/api/exec` runs as
**root** (the device-side agent is a root systemd service). Anyone who can reach
the server can run anything on any connected device. Keep the endpoint on the
internal network / behind the existing gateway, and treat `exec` as privileged.
Device-side file paths must be absolute; the platform rejects `..`.
