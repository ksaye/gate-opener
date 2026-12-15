#!/bin/sh
# Join the gate Pi to a Headscale/Tailscale tailnet so it is reachable whenever it has internet.
# Usage (once): sudo TS_LOGIN_SERVER=https://headscale.example.com TS_AUTHKEY=<one-time preauth key> ./tailscale.sh
#   key (Headscale): sudo headscale preauthkeys create --user <id> --expiration 1h
#   Leave TS_LOGIN_SERVER unset for Tailscale's own service.
# Idempotent; without TS_AUTHKEY it only (re)installs and configures.
set -e
. /etc/os-release
if ! command -v tailscale >/dev/null; then
	curl -fsSL "https://pkgs.tailscale.com/stable/debian/$VERSION_CODENAME.noarmor.gpg" -o /usr/share/keyrings/tailscale-archive-keyring.gpg
	curl -fsSL "https://pkgs.tailscale.com/stable/debian/$VERSION_CODENAME.tailscale-keyring.list" -o /etc/apt/sources.list.d/tailscale.list
	apt-get update -q
	DEBIAN_FRONTEND=noninteractive apt-get -y install tailscale
fi
# No telemetry/log upload (as on the other headscale nodes); nftables (the Pi has no iptables).
cat > /etc/default/tailscaled <<'EOF'
PORT="41641"
FLAGS="--no-logs-no-support"
TS_DEBUG_FIREWALL_MODE=nftables
EOF
systemctl enable tailscaled
systemctl restart tailscaled
sleep 2
if [ -n "${TS_AUTHKEY:-}" ]; then
	# --accept-routes=false: taking the tailnet's 192.168.1.0/24 route would hijack the Pi's own LAN (camera).
	# --accept-dns=false: keep the local resolver; the gate must work with no internet at all.
	tailscale up ${TS_LOGIN_SERVER:+--login-server "$TS_LOGIN_SERVER"} --authkey "$TS_AUTHKEY" --hostname gate-lpr \
		--accept-routes=false --accept-dns=false --ssh=false
fi
tailscale status | head -5
