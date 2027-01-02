#!/usr/bin/env bash
# Foreground service for the tested C3 Lite. No routing, DNS, or persistent profiles.
set -euo pipefail
udc=a600000.dwc3
config=/sys/kernel/config
gadget=$config/usb_gadget/ragepilot_vision
# AGNOS 20.8 faulted in ncm_free_inst during configfs removal. Never tear
# this gadget down or recreate it on a live kernel. Let a reboot clear it.
(( ($(cat /proc/sys/kernel/tainted) & 128) == 0 )) || { echo "Kernel fault recorded. Restart required." >&2; exit 1; }
for tool in ip nmcli dnsmasq findmnt tr mount; do command -v "$tool" >/dev/null; done
[[ $EUID == 0 && -f /data/ragepilot-lite && $(< /VERSION) == 20.8 ]]
[[ $(cat /sys/class/udc/$udc/state) == 'not attached' && ! -e /sys/class/net/usb0 ]]
[[ $(cat /sys/class/dual_role_usb/otg_default/data_role) != host ]]
[[ $(readlink -f /sys/bus/usb/devices/1-1) == */a800000.dwc3/* ]]
[[ -z $(ip -4 route show match 10.77.5.0/30 | grep -v '^default ' || :) ]]
[[ -z $(ip -4 route show root 10.77.5.0/30) ]]
if ! findmnt -rn -M "$config" -t configfs >/dev/null; then
  mount -t configfs none "$config"
fi
for file in "$config"/usb_gadget/*/UDC; do
  [[ ! -e $file || $(cat "$file") != "$udc" ]]
done
# Reserve this boot before the first write, even if a later operation fails.
mkdir /run/ragepilot-ncm-once
mkdir "$gadget"
(
  cd "$gadget"
  # Linux composite gadget IDs for this local bench prototype only.
  echo 0x1d6b > idVendor
  echo 0x0104 > idProduct
  echo 0xef > bDeviceClass
  echo 0x02 > bDeviceSubClass
  echo 0x01 > bDeviceProtocol
  mkdir strings/0x409
  echo RPUSB0501 > strings/0x409/serialnumber
  echo RagePilot > strings/0x409/manufacturer
  echo "RagePilot NCM test" > strings/0x409/product
  mkdir configs/c.1
  echo 0xc0 > configs/c.1/bmAttributes
  echo 2 > configs/c.1/MaxPower
  mkdir configs/c.1/strings/0x409
  echo "USB networking" > configs/c.1/strings/0x409/configuration
  mkdir functions/ncm.usb0
  ln -s functions/ncm.usb0 configs/c.1/
)
echo "$udc" > "$gadget/UDC"
[[ $(tr -d '\000' < "$gadget/functions/ncm.usb0/ifname") == usb0 ]]
for attempt in {1..50}; do
  if nmcli device set usb0 managed no 2>/dev/null; then break; fi
  sleep .1
done
nmcli device set usb0 managed no
ip addr add 10.77.5.1/30 dev usb0
ip link set usb0 up
exec dnsmasq --keep-in-foreground --conf-file=/dev/null --port=0 --bind-interfaces --interface=usb0 \
  --except-interface=lo --no-resolv --no-hosts --dhcp-range=10.77.5.2,10.77.5.2,255.255.255.252,1h \
  --dhcp-option=3 --dhcp-option=6 --dhcp-option=28,10.77.5.3 --leasefile-ro --pid-file= --log-facility=-
