# FocalTech FT9366 driver for libfprint (unofficial)

An experimental, unofficial libfprint driver for the **FocalTech FT9366**
fingerprint sensor behind a **Realtek RTS5811** USB bridge
(**USB ID `2808:a658`**), found in some ASUS Vivobook laptops.

> **Status: experimental.** It works for daily use on the developer's
> machine, but it has been tested on a single device and a single person.
> It is not part of upstream libfprint.

## Tested on

| | |
|---|---|
| Laptop | ASUS Vivobook Pro 15 (M6500QE) |
| OS | CachyOS (Arch Linux), fprintd + PAM (`sudo`, polkit, screen unlock) |
| libfprint base | 1.94.100 |

If you have a device with the same USB ID, reports (working or not) are very
welcome - see [Testing and reporting](#testing-and-reporting).

## How it works

- **Image driver.** The sensor delivers a 64x80, 12-bit image. The driver
  subtracts a background captured at activation, filters and crops it to 60x77.
- **Custom matcher.** NBIS finds too few minutiae on such a small image, so
  the driver uses its own matcher (`ft9366_match.c`): SIFT keypoints, a
  RANSAC similarity transform, and normalised cross-correlation over the
  aligned overlap. It is plugged in through new optional extract/match hooks
  in `FpImageDeviceClass` (the core changes in `libfprint/fpi-image-device.c`).
- **Encrypted templates.** A template contains the enhanced fingerprint
  image, so it is stored only encrypted (AES-256-GCM, key from a TPM-sealed
  systemd credential). Without a key the device refuses to open. Details:
  [TEMPLATE-ENCRYPTION.md](TEMPLATE-ENCRYPTION.md).

### Accuracy

On the development set (4 fingers x 20 images, one person) the threshold of
0.80 gives about **21% FRR with 15 enrollment images and no false accepts**.
This is a small dataset; the threshold will be retuned once more people
have been measured.

## Installation

### Arch Linux and derivatives

```sh
git clone -b ft9366 --depth 1 https://github.com/Zvegh0809/libfprint-ft9366 ~/libfprint-ft9366
cd ~/libfprint-ft9366/tools/ft9366/aur
makepkg -si
```

This builds the `libfprint-ft9366-git` package from this repository. It
provides and conflicts with `libfprint`, so pacman asks to remove the official
package once, and fprintd keeps working; `pacman -Syu` will not swap it back.
It also installs the `ft9366-setup-key` command. To update, run `git pull` in
the clone and `makepkg -si` again; to go back, run `sudo pacman -S libfprint`.

The same PKGBUILD will be published in the AUR as `libfprint-ft9366-git` once
AUR account registration reopens.

For driver development, point `source=` in `aur/PKGBUILD` at a local clone
(`git+file:///path/to/libfprint#branch=ft9366`); makepkg then builds its
committed state.

### Other distributions

Build with meson and install over the system libfprint. `--prefix=/usr` is
required, otherwise it lands in `/usr/local` and fprintd keeps loading the
system library:

```sh
git clone -b ft9366 https://github.com/Zvegh0809/libfprint-ft9366 ~/libfprint
cd ~/libfprint
meson setup build --prefix=/usr -Ddoc=false -Dgtk-examples=false
ninja -C build
sudo ninja -C build install
```

### Key setup and enrollment

```sh
sudo ft9366-setup-key        # Arch package; elsewhere: sudo sh ~/libfprint/tools/ft9366/ft9366-setup-key.sh
fprintd-enroll
fprintd-verify
```

The key needs a TPM2 (see the script header). The device stays closed until
the key exists.

The driver asks for 16 touches per finger. Move the finger slightly between
touches so different areas get covered.

### Fingerprint login (PAM)

The driver does not touch your PAM configuration; enable `pam_fprintd` for
each service where you want to use the fingerprint.

> [!WARNING]
> A broken PAM file can lock you out of `sudo`. Keep a root shell open
> (`sudo -i`) in another terminal while editing, and test before closing it.

The lines below keep the password first: type it as usual, or press
**Enter** on an empty prompt to be asked for your fingerprint.

```
auth       sufficient   pam_unix.so try_first_pass likeauth nullok
auth       sufficient   pam_fprintd.so
```

**sudo:** add the two lines at the top of the `auth` section in
`/etc/pam.d/sudo`, before any `auth include ...` line.

**Graphical authentication dialogs (polkit):** prompts such as KDE Plasma's
"Authentication Required" dialog use the separate `polkit-1` PAM service, so
enabling `sudo` alone does not enable them. Recent polkit versions ship this
file in `/usr/lib/pam.d/`; copy it to `/etc/pam.d/`, which takes precedence
and is not overwritten by package updates:

```sh
sudo cp /usr/lib/pam.d/polkit-1 /etc/pam.d/polkit-1
sudoedit /etc/pam.d/polkit-1
```

Add the same two lines at the top, so it looks like this:

```
#%PAM-1.0

auth       sufficient   pam_unix.so try_first_pass likeauth nullok
auth       sufficient   pam_fprintd.so
auth       include      system-auth
account    include      system-auth
password   include      system-auth
session    include      system-auth
```

Test it with `pkexec true`. After polkit updates, occasionally compare your
copy with the packaged one
(`diff /usr/lib/pam.d/polkit-1 /etc/pam.d/polkit-1`).

Prefer per-service files over editing `system-auth`, which would enable the
fingerprint for every service that includes it (login, `su`, the display
manager, …). See the [Arch Wiki: fprint](https://wiki.archlinux.org/title/Fprint)
page for more details.

## Security model and limitations

- Templates are protected **at rest**: copying `/var/lib/fprint` or the disk
  to another machine does not reveal them.
- On a running system, root can read both the key and the decrypted templates.
- The USB link between the sensor and the host is **neither encrypted nor
  authenticated**, and there is **no liveness detection**. Someone with
  physical access could replay a captured image.
- Use it for convenience (`sudo`, screen unlock), **not as the only factor**
  for disk encryption or other high-value secrets.

Please report security problems privately, as described in
[SECURITY.md](../../.github/SECURITY.md), not in a public issue.

## Known issues

- If a finger rests on the sensor when it activates, calibration retries for
  about 13 seconds, waiting for it to be lifted, then fails with an error
  (just try again, or cancel). Keep the sensor clear when starting. A finger
  resting there makes the sensor return all-zero frames until it gets the
  cold-start init again, so the retries re-send it; if any retry saw such
  frames, a finger still on the sensor at the end fails activation rather
  than being taken as the background.
- The sensor needs a cold-start init (`ft9366_seq_init`), which the driver
  sends on every open. Older builds of this driver did not: after a full
  power loss (or a finger during calibration) the chip ID still read fine
  but every frame was all zeros, and verification failed with "Finger on the
  sensor during calibration" although nothing touched it.
  `sudo python3 tools/ft9366/ft9366_diag.py` shows this state (all-zero
  frames, finger level stuck near `0x00a0`); `--init` sends the init first.
- The init was recorded once, from a sensor the Windows driver had already
  initialised. Where Windows reads a register before writing it, how the
  written value depends on the read one (bits set or cleared, a value saved
  and restored, written back unchanged) is inferred from that recording;
  a recording from a cold sensor would confirm it.

## Development tools

| File | Purpose |
|---|---|
| `ft9366_collect.py` | Capture raw images per finger for matcher development |
| `ft9366_diag.py` | Sensor health check: frame statistics and finger level only, **no images** |
| `ft9366_scrub_capture.py` | Replace the finger frames of a umockdev recording with a stripe pattern (fail-closed) |
| `ftm_eval.c` | FRR/FAR of the matcher on the collected images (build line in the file header) |
| `test_crypt.c`, `test_hooks.c` | Tests for template encryption and the driver hooks |
| `test_seq_ops.py` | Offline test: `ft9366_seq.h` matches `ft9366_seq.json`, and the init replays the Windows driver byte for byte |
| `ft9366_seq.json` | The command tables of `ft9366_seq.h` for the Python tools; an optional fifth field per command gives the dependent-write op (`writeback`, `set`, `clear`, `save:N`, `restore:N`) |
| `ft9366-setup-key.sh` | Create the template key and the fprintd drop-in |
| `aur/` | The `libfprint-ft9366-git` PKGBUILD |

Change `ft9366_seq.h` and `ft9366_seq.json` together, and run
`python3 tools/ft9366/test_seq_ops.py` afterwards.

`tests/ft9366/` holds the umockdev test (`meson test -C build ft9366`; here
and below, `build` is your build directory): a real recording of the
protocol in which the one finger frame was replaced with a generated stripe
pattern, so no fingerprint is published.

Any change to the command sequences breaks the replay, so the recording has
to be made again:

```sh
sudo modprobe usbmon
# keep fprintd off: "systemctl stop" is not enough, sudo's PAM module
# would start it again and it would hold the sensor ("Resource busy")
sudo systemctl mask --runtime --now fprintd
cd build && sudo tests/create-driver-test.py --test capture ft9366 && cd ..
python3 tools/ft9366/ft9366_scrub_capture.py tests/ft9366/capture.pcapng
# it deletes the capture.png made from the real image; run the command it
# prints to regenerate it from the scrubbed recording, then:
sudo rm -f /tmp/capture.pcapng-unfiltered.pcapng
meson test -C build ft9366
sudo systemctl unmask --runtime fprintd && sudo systemctl start fprintd
```

- **Timing:** do not touch the sensor until the tool prints "please swipe or
  press your finger", then wait about 2 seconds (calibration runs first) and
  press the fingertip firmly for 2-3 seconds. The side of a finger is often
  not detected. The scrub tool replaces the frame anyway, and refuses (writing
  nothing) if the sensor was touched during calibration or the touch was too
  light to tell apart from an empty sensor.
- If you interrupt `create-driver-test.py` with Ctrl+C, its `capture.py`
  child keeps running and holds the sensor: `sudo pkill -f tests/capture.py`.
- `create-driver-test.py` leaves the unfiltered capture, real image
  included, in `/tmp/capture.pcapng-unfiltered.pcapng`: the commands above
  delete it. Check `git diff --stat tests/ft9366` before committing: only
  `device`, `capture.pcapng` and `capture.png` may change.

The cold-start init changes the sensor's operating point slightly (the
empty-sensor mean was 30-45 counts higher in tests). Images collected with
`ft9366_collect.py` before the init was added were taken without it:
collect a new set before retuning `MATCH_THRESHOLD` with `ftm_eval`.

The data tools save **real fingerprint images** (by default under
`~/ft9366/data`). Never commit them, and delete them when you are done.

## Testing and reporting

Please report problems with this driver **here, in this repository's
issues**, not to upstream libfprint: the upstream maintainers do not ship or
support it. Include:

- laptop model and `lsusb | grep 2808`,
- whether enrollment and verification work, roughly how often verification
  fails,
- the fprintd log of a failing attempt (`journalctl -u fprintd`), with
  `G_MESSAGES_DEBUG=all` if possible. These logs contain no image data;
  do not set `FP_DEBUG_TRANSFER`, which dumps the raw USB traffic, images
  included.

## Clean-room statement

The protocol was derived solely by observing the USB traffic of the
Windows driver (usbmon). No vendor code is used. Reverse engineering for
interoperability is permitted under Article 6 of Directive 2009/24/EC.

## License

LGPL-2.1-or-later, like libfprint.
