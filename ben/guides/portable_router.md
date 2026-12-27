# Portable router (GL.iNet Beryl AX, GL-MT3000)

A Wi-Fi network that moves with the track, so the car and laptops work in any room.

## Settings (set 2026-12-02)
| | |
|---|---|
| Networks | **Robotics Club 5G** (use this) and **Robotics Club 2.4G** |
| 5 GHz | fixed channel 36 (no 60 s radar check), 80 MHz, full power, randomized BSSID off |
| Admin page | 192.168.8.1 (ask Ben for the password) |
| Power | USB-C, any 5 V / 3 A adapter |
| Internet | optional. Ethernet into the **2.5G (WAN)** port, or a phone on USB with Personal Hotspot on. The car network works without it |

## Put a car on it (once per car)
The car keeps its old network and adds this one. On the car (over ssh or USB, `192.168.55.1`):
```bash
read -s -p "Robotics Club 5G password: " P; echo; sudo nmcli connection add type wifi ifname '*' con-name RoboticsClub5G ssid "Robotics Club 5G" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$P" connection.autoconnect yes connection.autoconnect-priority 10 802-11-wireless.powersave 2; unset P
sudo nmcli connection modify robotlab-5G connection.autoconnect-priority 20    # club network still preferred when in range
```
`powersave 2` turns Wi-Fi power saving off (it caused lag and a dropout on 2026-11-30).
The car picks a network when it boots or loses its connection.

## Find the car on it
```bash
ssh <user>@<car-hostname>.local hostname -I        # the 192.168.8.x address
nmap -sn -n 192.168.8.0/24 | grep report           # or scan: .1 is the router
```
The first ssh to a new address asks to trust the key; it lists the car's old addresses if it is the same car.
Then set `CAR_HOST` in `car.env` to that address.

## Troubleshooting
- **Mac keeps jumping back to another network:** turn off Auto-Join for it in Wi-Fi settings.
- **"Connection timeout" joining 5 GHz right after a change:** wait a minute or use 2.4 GHz.
- **Car never appears:** most likely a mistyped Wi-Fi password in the command above (it does not echo). Re-enter it with
  `sudo nmcli connection modify RoboticsClub5G wifi-sec.psk "<password>"` and `sudo nmcli connection up RoboticsClub5G`;
  an error there says exactly what is wrong.
