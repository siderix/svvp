# Security Policy

## Reporting a Vulnerability

Please report security issues responsibly via GitHub Security Advisories at <https://github.com/siderix/svvp/security/advisories> or by emailing `wqzhao@ucsd.edu`. Include reproduction steps and affected file paths rather than filing a public issue with exploit details.

## Deployment Security Checklist

- **Protect `svvpd` Outside Isolated Board Links:** `svvpd` defaults to trusted laboratory LAN usage (`root` on `0.0.0.0:8787` without authentication so PYNQ CMA/MMIO access works out of the box on direct host-to-board links). On any shared network, configure `/etc/svvpd.env` (loaded by both [service/svvpd.service](service/svvpd.service) and `service/deploy_svvpd.sh --no-systemd`):
  - Set `SVVPD_AUTH_TOKEN` (and optional `SVVPD_ADMIN_TOKEN` for `/reload` and `/recover`) to enforce `Authorization: Bearer <token>` on mutations and `/programs/*`.
  - Restrict the listening interface (`SVVPD_BIND=127.0.0.1` or an isolated management interface) and confine `/reload` paths with `--allowed-bitstream-dir` (or `--disable-reload`).
  - Keep `--max-body-mb 64` and `--exec-timeout 30` enabled to bound HTTP uploads and DMA waits.
- **MCP Token Handling:** `service/svvp_mcp.py` only attaches `SVVP_AUTH_TOKEN` to explicitly configured (`SVVP_URL` / `SVVP_SERVERS`) or loopback origins.
- **Board Credentials:** Change the default `xilinx` password on PYNQ-Z2 and RFSoC 4x2 boards before exposing SSH or Jupyter services on a network, and never embed board passwords in scripts or Git history.
