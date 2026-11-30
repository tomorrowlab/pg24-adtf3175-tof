# Pi setup (`pi@pg24-tof-pi`)

What is configured on the Raspberry Pi 5, and why, so it can be rebuilt.
Everything here was done by hand over ssh. None of it is scripted.

## Layout

| Path | What |
|---|---|
| `~/control/` | Code from this repo, pushed with `tools/pi sync` (rsync, never deletes). **Not a git checkout.** Edit locally and sync. |
| `~/control/ground_calib.npz` | Ground-plane calibration for this camera mounting (`ground_profile.py --calibrate`). Machine-specific, gitignored, never overwritten by sync. |
| `~/control/lac_calib.npz` | Leg linkage calibration (`lac_sweep.py`): LAC % → leg height, which side each LAC drives, roll lever, camera mounting roll. Machine-specific, gitignored, never overwritten by sync. |
| `~/control/.direnv/` | venv created by `.envrc`'s `layout python3`; packages from `requirements-pi.txt`. `~/.bashrc` hooks direnv, so `cd ~/control` activates it in a login shell; elsewhere use `direnv exec ~/control CMD`. |
| `~/pg23-tof/ToF/` | ADI ToF SDK build; `.envrc` puts its Python binding on `PYTHONPATH`. |

`~/pg23-tof/control/` (an old git checkout of this repo) was deleted on
2026-10-22. Its calibration moved to `~/control/`. Its other untracked files
were a servo sweep (`gpio_test.py`) and some plots in `out/`. Its venv went
with it; the new one was rebuilt from the code's imports into
`requirements-pi.txt`.

## System changes

All made on 2026-10-22 for the Pico 2 link (see `firmware/README.md`).

- **I2C2 on GPIO12/13** for the Pico: `/boot/firmware/config.txt` gained

  ```
  [all]
  # PG24: I2C link to the Pico 2 motion MCU (Pico I2C0 GPIO16/17)
  dtoverlay=i2c2-pi5,pins_12_13
  ```

  The original file is backed up as `/boot/firmware/config.txt.bak-20261022`.
  The bus is `/dev/i2c-2`, at the default 100 kHz.

- **PCIe ASPM forced to `performance`** via
  `/etc/tmpfiles.d/pg24-openocd-aspm.conf`:

  ```
  w /sys/module/pcie_aspm/parameters/policy - - - - performance
  ```

  The GPIO sits on the RP1 chip behind PCIe. With power saving on, OpenOCD
  warns that the first bit-banged SWD pulses can come out at up to 20 MHz.
  This costs a little idle power.

- **Packages**: `i2c-tools` and `python3-smbus2` were already present
  (`i2cdetect`/`i2ctransfer` live in `/usr/sbin`, so they aren't on `pi`'s
  PATH). The `~/control` venv was populated from `requirements-pi.txt`.

Made on 2026-10-27 for the camera kit's direct ethernet link:

- **`eth0` static 192.168.75.1/24**, no gateway (wifi stays the default
  route). Set with `nmcli con modify netplan-eth0 ipv4.method manual
  ipv4.addresses 192.168.75.1/24 ipv4.never-default yes ipv6.method
  link-local`, which NetworkManager wrote back to
  `/etc/netplan/90-NM-75a1216a-…yaml`. The old DHCP profile is backed up as
  `/root/netplan-eth0.yaml.bak`. Plugging the Pi into a LAN on `eth0` now
  needs this reverted.
  **Replaced 2026-11-02:** both `/etc/netplan/90-NM-*.yaml` had been left
  0 bytes (written 10-30 18:49, likely a power loss mid-write; the Pi has
  been browning out), so `eth0` fell back to DHCP and had no address. They
  were moved to `/root/netplan-empty-2026-11-02/`, and the same settings are
  now a NetworkManager keyfile, `aditof-eth`
  (`/etc/NetworkManager/system-connections/aditof-eth.nmconnection`), made
  with `nmcli con add type ethernet ifname eth0 con-name aditof-eth
  connection.autoconnect-priority 10 ipv4.method manual ipv4.addresses
  192.168.75.1/24 ipv4.never-default yes ipv6.method link-local`.
- **`aditof` → 192.168.75.2** in `/etc/hosts`, and in cloud-init's
  `/etc/cloud/templates/hosts.debian.tmpl`, because cloud-init regenerates
  `/etc/hosts`.
- **`sshpass`** installed, for password logins to the kit.

Nothing else changed. OpenOCD is the stock Raspberry Pi package
(`0.12.0+rpt20250909`). It runs as `pi`, without sudo, because `pi` is in the
`gpio` group.

## Camera kit (`analog@aditof`)

The kit's root is a RAM overlay on the SD card, which is mounted read-only
at `/oldroot`. Lasting edits go there: `sudo mount -o remount,rw /oldroot`,
edit, `sudo mount -o remount,ro /oldroot` (it may say "busy"; a reboot
restores `ro`). Changed on 2026-10-27; copies of both files are in
[`kit/`](kit/):

- `/etc/systemd/network/25-wired-eth0.network`: added
  `Address=192.168.75.2/24` and kept `DHCP=yes`. The original is beside it as
  `.orig`.
- `/etc/systemd/system/eth0-retry-up.service`, enabled through a
  `multi-user.target.wants` symlink. At boot the stmmac driver sometimes
  fails "Failed to reset the dma" when opening `eth0`, and networkd then
  never retries. This oneshot runs `ip link set eth0 up` until the
  interface is up, for up to a minute. Seen once; the boot after the change
  came up without needing it.

The PHY is an ADIN1300 (ID 0x0283bc30) on the generic PHY driver; the
kernel has no `CONFIG_ADIN_PHY`. The kit's MAC address is random each boot.

## Rebuilding from scratch

```sh
# on the Pi
echo 'dtoverlay=i2c2-pi5,pins_12_13' | sudo tee -a /boot/firmware/config.txt
echo 'w /sys/module/pcie_aspm/parameters/policy - - - - performance' \
    | sudo tee /etc/tmpfiles.d/pg24-openocd-aspm.conf
sudo apt install openocd i2c-tools direnv sshpass
sudo nmcli con add type ethernet ifname eth0 con-name aditof-eth \
    connection.autoconnect-priority 10 ipv4.method manual \
    ipv4.addresses 192.168.75.1/24 ipv4.never-default yes ipv6.method link-local
for f in /etc/hosts /etc/cloud/templates/hosts.debian.tmpl; do
    echo '192.168.75.2 aditof aditof-eth' | sudo tee -a $f
done
sudo reboot

# from a dev machine, in this repo
tools/pi sync
tools/pi run pip install -r requirements-pi.txt
tools/pi run python3 ground_profile.py --calibrate   # on flat ground
```
