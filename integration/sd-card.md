# SD card health (Peter's group's card)

## What was found and fixed (11/11)

- Two dpkg file lists cut off mid-line (apt refused to run), 19 files in 16 packages with wrong
  checksums, and a corrupted FAT table on the boot partition. All repaired: packages reinstalled, boot
  partition fsck'd and its files verified byte for byte (backups in `~/rover_backups/`).
- **Evening baseline: `dpkg --verify` finds 0 damaged files** (`~/rover_backups/dpkg-verify-20261111-evening.txt`).

## Is the card dying? **Yes: replace it** (updated 11/11 18:00)

- 17:30: full check (`dpkg --verify`) found 0 damaged files. After a clean reboot at 17:46, the same
  check found **10 damaged files**, including the system compression library `libz` (5 of its 33
  blocks read back as all zeros). Those files hadn't been written since Aug-Oct and their timestamps
  didn't change: the card is returning different data than was stored. (The 17:30 check most likely
  read from the Pi's RAM cache, which hid it until the reboot forced fresh reads from the card.)
- The broken `libz` crashed rosbridge (so the GUI couldn't connect) and made anything compressing
  data hang. Fixed by installing a fresh zlib 1.3 ubuntu2.3 downloaded from Ubuntu; the other 9
  packages reinstalled.
- The card is a SanDisk 64 GB (made 07/2024, only 57 GB written), with no kernel I/O errors and
  no under-voltage this boot: it fails silently, which is the worst kind. Don't trust it for Demo Day.

## What else made it worse: power cuts while the Pi is writing

- The boot log shows three boots today (ending 13:18, 13:18 and 13:25) that ended **without a
  shutdown**: the power was cut. The Pi caches writes for a few seconds; a power cut loses or zeroes
  whatever hadn't reached the card yet. That matches what was found: truncated files, a zero-filled
  library (11/10), a damaged FAT table.
- **Automatic updates are on** (`unattended-upgrades`). ~15-20 min after every boot it tries to install
  ~60 package updates in the background. It has failed every day since 11/6 because of the broken
  dpkg lists, so it hadn't been doing anything. **Now that dpkg is fixed, it will succeed next boot**:
  if the rover's power is cut while it runs, that's exactly how files get half-written.

## Recommended

1. **Automatic updates: turned OFF 11/11** (re-enable: `sudo systemctl enable --now unattended-upgrades apt-daily.timer apt-daily-upgrade.timer`). It was:
   `sudo systemctl disable --now unattended-upgrades apt-daily.timer apt-daily-upgrade.timer`.
   Update by hand when you choose, with the rover on the bench.
2. **Shut down before cutting power:** `sudo poweroff` (or the GUI's shut down), wait for the green
   LED to stop, then switch off.
3. ~~Reboot once on purpose~~ Done 11/11 17:46: booted fine, boot files verified, boot partition clean, 0 failed services.
4. **Move to a new card now** (a High Endurance / PRO Endurance card, or a USB 3 SSD, which the Pi 5
   boots from and is far more robust). Image this one on the laptop first:
   `sudo dd if=/dev/mmcblk0 of=rover-$(date +%F).img bs=4M status=progress`, write it to the new
   card, then run `sudo dpkg --verify | grep -v ' c /'` on the new card and reinstall anything listed.
5. Check again in a few days: `sudo dpkg --verify | grep -v ' c /'` should still print nothing.
