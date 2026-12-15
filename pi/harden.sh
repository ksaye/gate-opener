#!/bin/sh
# Lock down the gate Pi: remove what it doesn't use, firewall, ssh, kernel settings, security updates.
# Idempotent; run from this directory after install.sh: sudo ./harden.sh
# Keeps: NetworkManager + the "Gate Opener" AP (dnsmasq), ssh (keys only), the gate-lpr service, GPIO tools.
set -e
LAN="192.168.1.0/24"      # house LAN (eth0)
AP="10.42.0.0/24"          # "Gate Opener" Wi-Fi AP (NetworkManager shared mode)

# --- packages nothing here uses. rpi-connect-lite is Raspberry Pi's cloud remote-access relay: never on a gate.
PURGE="rpi-connect-lite avahi-daemon bluez bluez-firmware cloud-init cloud-guest-utils build-essential gcc gcc-14
 g++ g++-14 make gdb strace manpages-dev manpages man-db mkvtoolnix ffmpeg ppp udisks2 ntfs-3g exfatprogs
 rpicam-apps-core rpicam-apps-lite firmware-atheros firmware-mediatek firmware-realtek firmware-libertas
 x11-utils x11-xserver-utils xauth ssh-import-id python3-pip rpi-update"
INSTALLED=$(for p in $PURGE; do dpkg-query -W -f='${Status} ${Package}\n' "$p" 2>/dev/null | awk '/ installed /{print $4}'; done)
[ -z "$INSTALLED" ] || DEBIAN_FRONTEND=noninteractive apt-get -y purge --autoremove $INSTALLED
apt-get -y autoremove --purge
apt-get clean

# --- automatic security updates (Debian-Security only; kernel/firmware stay manual)
DEBIAN_FRONTEND=noninteractive apt-get -y install unattended-upgrades nftables
printf 'APT::Periodic::Update-Package-Lists "1";\nAPT::Periodic::Unattended-Upgrade "1";\n' > /etc/apt/apt.conf.d/20auto-upgrades

# --- ssh: keys only (already), no root, no forwarding, only pi
cat > /etc/ssh/sshd_config.d/90-gate-hardening.conf <<'EOF'
PermitRootLogin no
PasswordAuthentication no
KbdInteractiveAuthentication no
X11Forwarding no
AllowTcpForwarding no
AllowAgentForwarding no
AllowUsers pi
MaxAuthTries 3
LoginGraceTime 20
EOF
sshd -t
systemctl reload ssh

# --- services: sshswitch turns ssh on from a file on the boot partition; not needed (ssh is enabled)
systemctl disable --now sshswitch.service 2>/dev/null || true

# --- Bluetooth radio off (takes effect at the next reboot)
grep -q '^dtoverlay=disable-bt' /boot/firmware/config.txt || printf '\n[all]\ndtoverlay=disable-bt\n' >> /boot/firmware/config.txt
systemctl disable --now hciuart.service 2>/dev/null || true

# --- kernel network settings
cat > /etc/sysctl.d/90-gate-hardening.conf <<'EOF'
net.ipv4.conf.all.accept_redirects = 0
net.ipv4.conf.default.accept_redirects = 0
net.ipv6.conf.all.accept_redirects = 0
net.ipv6.conf.default.accept_redirects = 0
net.ipv4.conf.all.accept_source_route = 0
net.ipv4.conf.all.rp_filter = 1
net.ipv4.conf.default.rp_filter = 1
net.ipv4.tcp_syncookies = 1
net.ipv4.icmp_echo_ignore_broadcasts = 1
kernel.dmesg_restrict = 1
kernel.kptr_restrict = 2
EOF
sysctl -q --system

# --- firewall: only ssh + status page from the LAN and the AP; DHCP/DNS for AP clients.
# Our own table only: never "flush ruleset", that would also wipe NetworkManager's nm-shared NAT table.
cat > /etc/nftables.conf <<EOF
#!/usr/sbin/nft -f
table inet gate_fw
delete table inet gate_fw
table inet gate_fw {
	chain input {
		type filter hook input priority filter; policy drop;
		iif lo accept
		ct state established,related accept
		ct state invalid drop
		ip protocol icmp limit rate 20/second accept
		meta l4proto ipv6-icmp accept
		udp dport 68 accept                                   # DHCP client replies (eth0)
		iifname "wlan0" udp dport { 53, 67 } accept           # DHCP + DNS for AP clients
		iifname "wlan0" tcp dport 53 accept
		ip saddr { $LAN, $AP } tcp dport { 22, 8080 } accept  # ssh + status page
		ip saddr $AP tcp dport 3233 accept                    # LoRa modem pulling an OTA image (gate-modem flash-wifi)
		ip6 saddr fe80::/10 tcp dport 22 accept                # link-local ssh as a last resort
		udp dport 41641 accept                                # tailscale direct (peer-to-peer) packets
		iifname "tailscale0" tcp dport { 22, 8080 } accept    # ssh + status page over the tailnet
		limit rate 5/minute log prefix "gate_fw drop: " level info
	}
}
EOF
nft -c -f /etc/nftables.conf
if [ "${1:-}" = "--no-rollback" ]; then
	nft -f /etc/nftables.conf
else
	# Dead-man switch: the rules come back out in 3 minutes unless "systemctl stop gate-fw-rollback.timer"
	# is run after checking that ssh still works from a NEW connection.
	systemctl stop gate-fw-rollback.timer 2>/dev/null || true
	systemd-run --quiet --unit=gate-fw-rollback --on-active=180 /usr/sbin/nft delete table inet gate_fw
	nft -f /etc/nftables.conf
	echo "firewall loaded; confirm with: sudo systemctl stop gate-fw-rollback.timer (auto-removed in 3 min)"
fi
systemctl enable nftables.service

# --- the gate service itself: read-only OS, private /tmp, no kernel tweaks (not NoNewPrivileges: the
# LoRa reboot command uses sudo).
install -d /etc/systemd/system/gate-lpr.service.d
cat > /etc/systemd/system/gate-lpr.service.d/hardening.conf <<'EOF'
[Service]
ProtectSystem=full
PrivateTmp=yes
ProtectKernelTunables=yes
ProtectKernelModules=yes
ProtectKernelLogs=yes
ProtectControlGroups=yes
# ProtectClock would drop CAP_SYS_TIME: the service sets the clock from GPS time (no NTP at the gate)
ProtectClock=no
ProtectHostname=yes
RestrictNamespaces=yes
RestrictRealtime=yes
LockPersonality=yes
EOF
systemctl daemon-reload
echo "hardening applied; restart gate-lpr (or reboot) to apply the service sandbox"
