#!/bin/sh
# Install/update gate-lpr on the gate Pi. Run from this directory: sudo ./install.sh
set -e
# After this, lock the Pi down with: sudo ./harden.sh
install -d -o pi /opt/gate-lpr
[ -x /opt/gate-lpr/venv/bin/python ] || python3 -m venv /opt/gate-lpr/venv
/opt/gate-lpr/venv/bin/pip -q install -r requirements.txt
install -m 755 gate_lpr.py /opt/gate-lpr/
# Person/vehicle/animal model (YOLOX-tiny, Apache-2.0), checked against its known hash.
M=/var/lib/gate-lpr/yolox_tiny.onnx
install -d -o pi /var/lib/gate-lpr
[ -s $M ] || curl -fsSL -o $M https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx
echo "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7  $M" | sha256sum -c -
install -m 644 gate-lpr.service /etc/systemd/system/
install -m 644 99-lprcam.rules /etc/udev/rules.d/
udevadm control --reload && udevadm trigger --subsystem-match=video4linux
# The LoRa reboot command (downlink fPort 23) runs `sudo -n systemctl reboot` as pi.
echo 'pi ALL=(root) NOPASSWD: /usr/bin/systemctl reboot' > /etc/sudoers.d/gate-lpr-reboot
chmod 0440 /etc/sudoers.d/gate-lpr-reboot
visudo -cf /etc/sudoers.d/gate-lpr-reboot
# HA's Tailscale switch (downlink fPort 29) turns tailscaled on/off as pi.
echo 'pi ALL=(root) NOPASSWD: /usr/bin/systemctl enable --now tailscaled.service, /usr/bin/systemctl disable --now tailscaled.service' > /etc/sudoers.d/gate-lpr-tailscale
chmod 0440 /etc/sudoers.d/gate-lpr-tailscale
visudo -cf /etc/sudoers.d/gate-lpr-tailscale
# gate-modem: flash the LoRa modem over USB (esptool, own venv, wheels only) or Wi-Fi (Espressif's espota.py).
[ -x /opt/gate-lpr/tools-venv/bin/python ] || python3 -m venv /opt/gate-lpr/tools-venv
/opt/gate-lpr/tools-venv/bin/pip -q install --only-binary :all: esptool==5.7.0
install -m 644 espota.py /opt/gate-lpr/tools-venv/espota.py
install -m 755 gate-modem /usr/local/bin/gate-modem
echo 'pi ALL=(root) NOPASSWD: /usr/bin/systemctl stop gate-lpr.service, /usr/bin/systemctl start gate-lpr.service' > /etc/sudoers.d/gate-lpr-modem
chmod 0440 /etc/sudoers.d/gate-lpr-modem
visudo -cf /etc/sudoers.d/gate-lpr-modem
# The modem's OTA password (your password store) for gate-modem flash-wifi, if not there yet:
#   printf 'OTA_PASSWORD=%s\n' '<password>' > /etc/gate-lpr/modem.env; chown root:pi ...; chmod 0640 ...
[ -f /etc/gate-lpr/modem.env ] || echo "NOTE: create /etc/gate-lpr/modem.env (OTA_PASSWORD=...) for gate-modem flash-wifi"
# Hold the relay GPIO low from the first moment of boot (takes effect at the next reboot).
grep -q '^gpio=17=op,dl' /boot/firmware/config.txt || printf '\n[all]\ngpio=17=op,dl\n' >> /boot/firmware/config.txt
# DHT22 / AM2302 enclosure sensor on GPIO4 (pin 7), read through the kernel's dht11 IIO driver (next reboot).
grep -q '^dtoverlay=dht11' /boot/firmware/config.txt || printf '\n[all]\ndtoverlay=dht11,gpiopin=4\n' >> /boot/firmware/config.txt
systemctl daemon-reload
systemctl enable gate-lpr
systemctl restart gate-lpr
