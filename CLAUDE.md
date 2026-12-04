# MantaTestBench: field session notes for the laptop agent

## Purpose

Colleagues use this GUI to get images from the BTS2 Manta camera. The camera
connects directly to the laptop with one Ethernet cable. There is no switch and
no IOC between them. EPICS is not necessary.

First session: 2026-12-05, 11:00, at the BTS transfer line. Access is controlled
because of maintenance work.

Use branch `2d-quad-scan`. Ignore the "2D Scan" panel.

## The camera

This is the expected camera: the only Manta G-235B on any ALS camera IOC. The
values come from the production IOC `ccd_bts2` (host `bldiag2`) on 2026-12-04:

| Item | Value |
|---|---|
| Model | Manta G-235B |
| Serial number | `50-0503549284` |
| IP address in production | `10.16.16.142` |
| IP mode | Unknown: persistent or DHCP reservation |
| `GevSCPSPacketSize` | 1500 |
| Production PV prefix | `BTS2:` (alias `BTS:cam2`) |
| IOC owner | Steve Hunt |

The production IOC opens the camera at `10.16.16.142`. Thus:

- **Do not change the camera IP address.** Do not use Force IP. Do not set
  `GevIPConfigurationMode`, `GevPersistentIPAddress` or
  `GevPersistentSubnetMask`. If you change them, BTS2 stops working when the
  camera goes back to its network.
- Change only the laptop side.

**Make sure it is this camera.** Compare the serial number from the listing
script (see "Find the camera with no GUI") with the table:

- Same serial: the table applies.
- Another BTS camera (Manta G-145B): the production IOCs use
  `10.16.16.141` to `.146`, and all ALS camera IOCs use addresses in
  `10.16.16.0/24`. The laptop setup below works without changes. The same rule
  applies: do not change the camera IP.
- A camera on no IOC (for example, a new installation): its IP mode is not
  known. The factory setting is DHCP with link-local fallback, which the
  laptop setup covers. If someone set a persistent address in another subnet,
  use the tcpdump step to find it. Do not change its IP: an IOC for it can be
  in preparation (Steve Hunt has `bts-cam2` and `bts2-otr` IOC projects on
  git.als.lbl.gov).

The laptop uses `10.16.16.250`. Do not use an address from the list above,
for example `.140` is the BR5 camera.

## Start the GUI

```
source .venv/bin/activate      # or the venv the laptop uses
python test_bench_gui.py
```

`vmbpy` comes from the Vimba X SDK, not from PyPI (see `requirements.txt`).

Operator steps:

1. The GUI starts in hardware trigger mode (Line1). With no trigger cable, no
   frames come. Click **Mode: Hardware Trigger (Line1)** to change to free run.
2. Click **Browse** and select a folder that exists. Do this before you save.
   `_save_frame` does not check the result of `cv2.imwrite`. If the folder does
   not exist, the GUI shows "Saved:" but writes no file.
3. Set exposure and gain, then click **Apply**. Exposure uses the
   `ExposureTimeAbs` feature (Manta naming).
4. Use **Snap** or the live stream. Click **Save Frame + Metadata** to write a
   16-bit TIFF and a `.txt` sidecar.
5. **Arm Auto-Save** saves every triggered frame. It is for hardware-trigger
   use only.

The status bar shows EPICS PVs as disconnected. This is correct:
`pv_config.json` points to an SSH tunnel that is not used here. The camera is
not affected.

## Network setup

The laptop needs internet through WiFi, because the agent runs on it. The wired
port is for the camera only.

**Rule: never set a gateway on the wired port.** A gateway can take the default
route from WiFi. Then the agent loses its connection.

The wired port gets two addresses. Thus it works if the camera keeps
`10.16.16.142` (persistent mode). It also works if the camera falls back to
link-local (DHCP mode, because there is no DHCP server on a direct cable).

1. Find the interface and the profiles:
   ```
   ip -br link
   nmcli -t -f NAME,DEVICE,TYPE con show
   ```
2. If a wired profile already worked with the YAG test camera, and the port is
   not used for other networks, change that profile. This keeps its firewall
   zone:
   ```
   sudo nmcli con mod "<profile>" ipv4.method manual \
     ipv4.addresses "10.16.16.250/24,169.254.100.1/16" \
     ipv4.gateway "" ipv6.method disabled
   sudo nmcli con up "<profile>"
   ```
   If not, make a new profile:
   ```
   sudo nmcli con add type ethernet ifname <iface> con-name manta-direct \
     ipv4.method manual ipv4.addresses "10.16.16.250/24,169.254.100.1/16" \
     ipv4.gateway "" ipv6.method disabled
   sudo nmcli con up manta-direct
   ```
3. Make sure that WiFi is still the default route: `ip route show default`.
4. After the camera gets power, wait 30 to 60 seconds. In DHCP mode the camera
   goes to link-local only after its DHCP request times out.

## Find the camera with no GUI

List the cameras that Vimba X can see:

```
python - <<'EOF'
import vmbpy
with vmbpy.VmbSystem.get_instance() as vmb:
    for c in vmb.get_all_cameras():
        print(c.get_id(), c.get_model(), c.get_serial(), c.get_interface_id())
EOF
```

If you do not know the camera IP address, capture its boot traffic. Start the
capture, then power-cycle the camera or disconnect and connect the cable again:

```
sudo tcpdump -ni <iface> 'arp or udp port 67 or udp port 3956'
```

- DHCP requests (port 67) from the camera MAC: the camera is in DHCP mode. It
  goes to `169.254.x.x` after the timeout.
- ARP packets from a `10.16.16.x` address: the camera is in persistent mode.
  If the address is not `.142`, add an address in its subnet to the laptop
  profile. Do not change the camera.

## Troubleshooting

| Symptom | Possible cause | Action |
|---|---|---|
| No link (`ip -br link` shows DOWN), camera LEDs off | The camera gets power over Ethernet from a PoE switch. The laptop cannot supply PoE. | Use a PoE injector or the 12 V Hirose power supply. Ask Steve Hunt. |
| GUI: "No cameras found." | Camera not powered, link down, or camera still in DHCP timeout | Check the link. Wait 60 s. Run the listing script. Use tcpdump. |
| Camera found, but it does not open | Another application has the camera, or the laptop is not in the camera subnet | Close Vimba X Viewer. Check the laptop addresses against the camera IP. |
| Camera opens, but no image and "Dropped" increases | Packet size is larger than the MTU, or the firewall blocks the UDP stream | The packet size was 1500 in production. Check `ip link` MTU. Put the interface in a trusted zone: `sudo firewall-cmd --zone=trusted --change-interface=<iface>` (firewalld) or `sudo ufw allow in on <iface>` (ufw). |
| Camera opens, "Waiting for hardware trigger…" | GUI is in hardware trigger mode | Change to free run (see "Start the GUI"). |
| Status bar: "Could not set ExposureTimeAbs" | Unusual feature name on this firmware | Open the camera with vmbpy and list the exposure features. Tell Kirk before you change the code. |
| Image is black or saturated | Exposure or gain | Change exposure. Use "Auto-stretch display" to see weak signals. |
| Agent lost internet after the network change | A gateway or default route is on the wired port | `sudo nmcli con mod "<profile>" ipv4.gateway "" ipv4.never-default yes`, then `con up` again. |

## After the session

1. Close the GUI.
2. Connect the camera to its production network again.
3. Ask Steve Hunt to power-cycle the camera or restart `ccd_bts2`. The GUI
   changes trigger and pixel format settings in the camera. These changes stay
   until the camera is power-cycled.
4. If the `manta-direct` profile is not necessary any more, delete it:
   `sudo nmcli con delete manta-direct`.

## Limits for the agent

- Do not write to camera IP settings (see "The camera").
- Do not connect to production hosts or IOCs, and do not write PVs.
- Do not change the WiFi connection.
- Code changes: tell Kirk first. Do not push without his approval.
