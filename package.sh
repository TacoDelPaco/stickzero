#!/usr/bin/env bash
set -euo pipefail

VERSION="0.1.15"
PKG_NAME="stickzero"
ARCH="arm64"
BIN="target/aarch64-unknown-linux-musl/release/stickzero"
ICON="assets/stickzero_100.png"
STAGE="build/deb/${PKG_NAME}_${VERSION}_${ARCH}"

if [ ! -f "$BIN" ]; then
    echo "Building static AArch64 binary for CardputerZero (Cortex-A53)..."
    cargo build --release --target aarch64-unknown-linux-musl
fi

rm -rf "$STAGE"
mkdir -p \
    "$STAGE/DEBIAN" \
    "$STAGE/usr/lib/tmpfiles.d" \
    "$STAGE/usr/lib/udev/rules.d" \
    "$STAGE/usr/share/polkit-1/rules.d" \
    "$STAGE/usr/share/APPLaunch/applications" \
    "$STAGE/usr/share/APPLaunch/bin" \
    "$STAGE/usr/share/APPLaunch/share/images" \
    "dist"

cp "$BIN" "$STAGE/usr/share/APPLaunch/bin/stickzero"
chmod 755 "$STAGE/usr/share/APPLaunch/bin/stickzero"

cp "$ICON" "$STAGE/usr/share/APPLaunch/share/images/stickzero_100.png"
chmod 644 "$STAGE/usr/share/APPLaunch/share/images/stickzero_100.png"

cat > "$STAGE/usr/lib/udev/rules.d/70-stickzero.rules" <<'EOF'
# Allow StickZero (input group / active seat) to read USB & Bluetooth RC radios / gamepads
# on both evdev (/dev/input/event*) and hidraw (/dev/hidraw*, e.g. ExpressLRS BLE CH8 -> A7+).
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ENV{ID_INPUT_JOYSTICK}=="1", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*EdgeTX*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*OpenTX*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*RadioMaster*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*Radiomaster*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*ELRS*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*ExpressLRS*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*FrSky*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*BETAFPV*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*Jumper*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*TBS*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*Joystick*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="*Gamepad*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", KERNELS=="0005:*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", ENV{ID_INPUT_JOYSTICK}=="1", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", KERNELS=="0003:*", ATTRS{name}=="*EdgeTX*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", KERNELS=="0003:*", ATTRS{name}=="*OpenTX*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", KERNELS=="0003:*", ATTRS{name}=="*RadioMaster*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", ATTRS{name}=="*ELRS*", GROUP="input", MODE="0660", TAG+="uaccess"
ACTION=="add|change", SUBSYSTEM=="hidraw", ATTRS{name}=="*ExpressLRS*", GROUP="input", MODE="0660", TAG+="uaccess"
KERNEL=="rfkill", GROUP="netdev", MODE="0664", TAG+="uaccess"
EOF
chmod 644 "$STAGE/usr/lib/udev/rules.d/70-stickzero.rules"

cat > "$STAGE/usr/lib/tmpfiles.d/stickzero.conf" <<'EOF'
# Allow StickZero (video / netdev groups) to manage LCD backlight and Wi-Fi rfkill state cleanly.
z /sys/class/backlight/*/brightness 0664 root video -
z /dev/rfkill 0664 root netdev -
z /sys/class/rfkill/*/soft 0664 root netdev -
EOF
chmod 644 "$STAGE/usr/lib/tmpfiles.d/stickzero.conf"

cat > "$STAGE/usr/share/polkit-1/rules.d/70-stickzero.rules" <<'EOF'
// Allow StickZero (launched via APPLaunch user service) to toggle Wi-Fi in NetworkManager without interactive polkit prompts.
polkit.addRule(function(action, subject) {
    if ((action.id == "org.freedesktop.NetworkManager.enable-disable-wifi" ||
         action.id == "org.freedesktop.NetworkManager.network-control") &&
        (subject.isInGroup("netdev") || subject.isInGroup("sudo") || subject.isInGroup("input"))) {
        return polkit.Result.YES;
    }
});
EOF
chmod 644 "$STAGE/usr/share/polkit-1/rules.d/70-stickzero.rules"

cat > "$STAGE/usr/share/APPLaunch/applications/stickzero.desktop" <<'EOF'
[Desktop Entry]
Name=StickZero
Comment=Minimal native Rust 3D FPV quadcopter simulator for CardputerZero
Exec=/usr/share/APPLaunch/bin/stickzero
Terminal=false
Icon=share/images/stickzero_100.png
Type=Application
EOF

cat > "$STAGE/DEBIAN/postinst" <<'EOF'
#!/bin/sh
set -e

# 1. Reload udev rules so USB/BT controllers (/dev/input/event*, /dev/hidraw*) and /dev/rfkill get access immediately
if command -v udevadm >/dev/null 2>&1; then
    udevadm control --reload-rules >/dev/null 2>&1 || true
    udevadm trigger --subsystem-match=input >/dev/null 2>&1 || true
    udevadm trigger --subsystem-match=hidraw >/dev/null 2>&1 || true
    udevadm trigger --name-match=rfkill >/dev/null 2>&1 || true
fi

# 2. Apply tmpfiles.d rule so /sys/class/backlight/*/brightness and rfkill soft flags are writable
if command -v systemd-tmpfiles >/dev/null 2>&1; then
    systemd-tmpfiles --create /usr/lib/tmpfiles.d/stickzero.conf >/dev/null 2>&1 || true
fi

# 3. Lock BlueZ [LE] defaults AND already-paired BLE HID controller [ConnectionParameters]
#    to the strict 7.50ms BLE floor (Min=6, Max=6, Latency=0, Timeout=600) + FastConnectable
#    so Raspberry Pi CM0 drains BLE HID notifications at 133 Hz with zero slave-latency queuing.
if command -v awk >/dev/null 2>&1; then
    BT_TMPDIR="$(mktemp -d /tmp/stickzero-bt.XXXXXX)"
    BT_CHANGED=0

    BT_CONF="/etc/bluetooth/main.conf"
    if [ -f "$BT_CONF" ]; then
        awk '
        function flush_gen() {
            if (!s_fc) print "FastConnectable = true"
        }
        function flush_le() {
            if (!s_min) print "MinConnectionInterval=6"
            if (!s_max) print "MaxConnectionInterval=6"
            if (!s_lat) print "ConnectionLatency=0"
            if (!s_sup) print "ConnectionSupervisionTimeout=600"
        }
        BEGIN {
            in_gen = 0; saw_gen = 0; s_fc = 0
            in_le = 0; saw_le = 0; s_min = 0; s_max = 0; s_lat = 0; s_sup = 0
        }
        /^\[.*\]/ {
            if (in_gen) {
                flush_gen()
                in_gen = 0
            }
            if (in_le) {
                flush_le()
                in_le = 0
            }
            if ($0 ~ /^\[General\][[:space:]]*$/) {
                in_gen = 1
                saw_gen = 1
            } else if ($0 ~ /^\[LE\][[:space:]]*$/) {
                in_le = 1
                saw_le = 1
            }
            print
            next
        }
        in_gen && /^[[:space:]]*#?[[:space:]]*FastConnectable[[:space:]]*=/ {
            if (!s_fc) { print "FastConnectable = true"; s_fc = 1 }
            next
        }
        in_le && /^[[:space:]]*#?[[:space:]]*MinConnectionInterval[[:space:]]*=/ {
            if (!s_min) { print "MinConnectionInterval=6"; s_min = 1 }
            next
        }
        in_le && /^[[:space:]]*#?[[:space:]]*MaxConnectionInterval[[:space:]]*=/ {
            if (!s_max) { print "MaxConnectionInterval=6"; s_max = 1 }
            next
        }
        in_le && /^[[:space:]]*#?[[:space:]]*ConnectionLatency[[:space:]]*=/ {
            if (!s_lat) { print "ConnectionLatency=0"; s_lat = 1 }
            next
        }
        in_le && /^[[:space:]]*#?[[:space:]]*ConnectionSupervisionTimeout[[:space:]]*=/ {
            if (!s_sup) { print "ConnectionSupervisionTimeout=600"; s_sup = 1 }
            next
        }
        { print }
        END {
            if (in_gen) {
                flush_gen()
            } else if (!saw_gen) {
                print ""
                print "[General]"
                flush_gen()
            }
            if (in_le) {
                flush_le()
            } else if (!saw_le) {
                print ""
                print "[LE]"
                flush_le()
            }
        }
        ' "$BT_CONF" > "$BT_TMPDIR/main.conf"
        if ! cmp -s "$BT_CONF" "$BT_TMPDIR/main.conf"; then
            BT_CHANGED=1
        else
            rm -f "$BT_TMPDIR/main.conf"
        fi
    fi

    # Stage [ConnectionParameters] updates for any already-paired BLE HID controller/radio
    INFO_IDX=0
    for INFO_FILE in /var/lib/bluetooth/*/*/info; do
        [ -f "$INFO_FILE" ] || continue
        if grep -Eiq '(00001812-0000-1000-8000-00805f9b34fb|^Appearance=0x03c[34]|^Name=.*(ELRS|ExpressLRS|Joystick|Gamepad|Controller|Xbox|8BitDo|RadioMaster|EdgeTX|Jumper|FrSky|BetaFPV|TBS))' "$INFO_FILE" \
           && ! grep -Eiq '(^Appearance=0x03c[12]|^Name=.*(Mouse|Keyboard|Trackpad|Audio|Speaker|Headphone|AirPod|Buds))' "$INFO_FILE"; then
            INFO_IDX=$((INFO_IDX + 1))
            STAGE_INFO="$BT_TMPDIR/info_${INFO_IDX}"
            awk '
            function flush_cp() {
                if (!s_min) print "MinInterval=6"
                if (!s_max) print "MaxInterval=6"
                if (!s_lat) print "Latency=0"
                if (!s_sup) print "Timeout=600"
            }
            BEGIN { in_cp = 0; saw_cp = 0; s_min = 0; s_max = 0; s_lat = 0; s_sup = 0 }
            /^\[.*\]/ {
                if (in_cp) {
                    flush_cp()
                    in_cp = 0
                }
                if ($0 ~ /^\[ConnectionParameters\][[:space:]]*$/) {
                    in_cp = 1
                    saw_cp = 1
                }
                print
                next
            }
            in_cp && /^[[:space:]]*MinInterval[[:space:]]*=/ {
                if (!s_min) { print "MinInterval=6"; s_min = 1 }
                next
            }
            in_cp && /^[[:space:]]*MaxInterval[[:space:]]*=/ {
                if (!s_max) { print "MaxInterval=6"; s_max = 1 }
                next
            }
            in_cp && /^[[:space:]]*Latency[[:space:]]*=/ {
                if (!s_lat) { print "Latency=0"; s_lat = 1 }
                next
            }
            in_cp && /^[[:space:]]*Timeout[[:space:]]*=/ {
                if (!s_sup) { print "Timeout=600"; s_sup = 1 }
                next
            }
            { print }
            END {
                if (in_cp) {
                    flush_cp()
                } else if (!saw_cp) {
                    print ""
                    print "[ConnectionParameters]"
                    flush_cp()
                }
            }
            ' "$INFO_FILE" > "$STAGE_INFO"
            if ! cmp -s "$INFO_FILE" "$STAGE_INFO"; then
                printf '%s\t%s\n' "$STAGE_INFO" "$INFO_FILE" >> "$BT_TMPDIR/info_map"
                BT_CHANGED=1
            else
                rm -f "$STAGE_INFO"
            fi
        fi
    done

    if [ "$BT_CHANGED" -eq 1 ]; then
        BT_WAS_ACTIVE=0
        if command -v systemctl >/dev/null 2>&1 && systemctl is-active --quiet bluetooth.service 2>/dev/null; then
            BT_WAS_ACTIVE=1
            # Stop bluetoothd before updating /var/lib/bluetooth/*/*/info so it cannot overwrite our edits
            systemctl stop bluetooth.service >/dev/null 2>&1 || true
        fi
        if [ -f "$BT_TMPDIR/main.conf" ]; then
            cat "$BT_TMPDIR/main.conf" > "$BT_CONF"
        fi
        if [ -f "$BT_TMPDIR/info_map" ]; then
            while IFS="$(printf '\t')" read -r SRC_INFO DST_INFO; do
                [ -f "$SRC_INFO" ] && [ -f "$DST_INFO" ] && cat "$SRC_INFO" > "$DST_INFO"
            done < "$BT_TMPDIR/info_map"
        fi
        if [ "$BT_WAS_ACTIVE" -eq 1 ]; then
            systemctl start bluetooth.service >/dev/null 2>&1 || true
        fi
    fi
    rm -rf "$BT_TMPDIR"
fi

exit 0
EOF
chmod 755 "$STAGE/DEBIAN/postinst"

cat > "$STAGE/DEBIAN/control" <<EOF
Package: ${PKG_NAME}
Version: ${VERSION}
Section: games
Priority: optional
Architecture: ${ARCH}
Maintainer: omghax.base.eth <262865+TacoDelPaco@users.noreply.github.com>
Homepage: https://github.com/TacoDelPaco/stickzero
Description: Minimal native Rust 3D FPV quadcopter simulator for CardputerZero
 Ultra-lightweight 3D FPV tinywhoop simulator inspired by StickTime-Pi, written in
 pure Rust with zero external dependencies. Renders directly to CardputerZero's
 320x170 ST7789v3 RGB565 framebuffer and supports USB-C and Bluetooth controllers.
EOF

OUT_DEB="dist/${PKG_NAME}_${VERSION}_${ARCH}.deb"
dpkg-deb --root-owner-group -b "$STAGE" "$OUT_DEB"
echo "Created CardputerZero APPLaunch package: $OUT_DEB"
ls -lh "$OUT_DEB"
