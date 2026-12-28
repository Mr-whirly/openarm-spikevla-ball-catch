#!/usr/bin/env bash
# Configure host CAN interfaces only. Does not transmit any motor command.
# Defaults audited in enactic/openarm_can 26b266ae90c36ead9f84dcba2d747c4762a94c18.
set -euo pipefail
if [[ "$EUID" -ne 0 ]]; then
    echo 'Configuring SocketCAN requires CAP_NET_ADMIN. Run this script with sudo.' >&2
    exit 1
fi
for catch_iface in can0 can1; do
    catch_sys="/sys/class/net/$catch_iface"
    [[ -d "$catch_sys" ]] || { echo "Missing $catch_iface" >&2; exit 1; }
    [[ "$(cat "$catch_sys/type")" == 280 ]] || { echo "$catch_iface is not CAN" >&2; exit 1; }
    catch_driver="$(basename "$(readlink -f "$catch_sys/device/driver")")"
    [[ "$catch_driver" == peak_usb ]] || { echo "Unexpected driver on $catch_iface" >&2; exit 1; }
    catch_usb="$(dirname "$(readlink -f "$catch_sys/device")")"
    [[ "$(cat "$catch_usb/idVendor"):$(cat "$catch_usb/idProduct")" == '0c72:0011' ]] || {
        echo "Unexpected USB adapter on $catch_iface" >&2; exit 1;
    }
done
# Bring both down first, so no pending frames remain during reconfiguration.
for catch_iface in can0 can1; do
    /usr/sbin/ip link set dev "$catch_iface" down
done
for catch_iface in can0 can1; do
    /usr/sbin/ip link set dev "$catch_iface" type can \
        bitrate 1000000 sample-point 0.75 \
        dbitrate 5000000 dsample-point 0.75 dsjw 2 \
        fd on restart-ms 0
    /usr/sbin/ip link set dev "$catch_iface" up
    /usr/sbin/ip -details -statistics link show dev "$catch_iface"
done
echo 'Host interfaces configured: 1 Mbps arbitration / 5 Mbps data, CAN FD.'
echo 'No enable, disable, homing, zeroing, control, or motor parameter writes were sent.'
