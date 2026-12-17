#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Installs bootrgb into a prefix. Run without arguments for help.

set -eu

usage() {
	cat <<'EOF'
Usage: ./install.sh --prefix=<path>

Installs bootrgb (build it first with `cargo build --release`, and the GUI
with `cargo build --release -p bootrgb-gtk`):
  <prefix>/bin/bootrgb
  <prefix>/bin/bootrgb-gtk           with its desktop file, AppStream
                                     metadata and icon (only if it was built)
  <prefix>/lib/dinit.d/bootrgb, <prefix>/lib/dinit.d/bootrgb-sync
  <prefix>/lib/udev/rules.d/60-bootrgb.rules
                                     device access for the user's session
  <prefix>/lib/modules-load.d/bootrgb.conf
                                     loads i2c-dev at boot
  <prefix>/lib/elogind/system-sleep/bootrgb
                                     restarts the boot service after waking
                                     from sleep
  <prefix>/share/doc/bootrgb/        README.md, ARCHITECTURE.md, NOTICE,
                                     config.example.json, bootrgb.default,
                                     bootrgb.cfg (GRUB drop-in)

The dinit services refer to the installed binary. Nothing is enabled and
nothing is written to /etc; copy bootrgb.default to /etc/default/bootrgb if
you need to change its settings, and enable the services with dinitctl.
udev, modules-load.d and elogind read only /usr/lib and /etc, so the rules,
the module list and the sleep hook take effect with --prefix=/usr. RGB memory on AMD boards also
needs the kernel parameter acpi_enforce_resources=lax: copy bootrgb.cfg to
/etc/default/grub.d/ and run update-grub. The Chimera package does all of
this by itself.

Examples:
  ./install.sh --prefix=/usr          system-wide, needs root (sudo or doas)
  ./install.sh --prefix=/usr/local    system-wide, needs root
  ./install.sh --prefix=~/.local      for the current user only
EOF
}

prefix=""

for arg in "$@"; do
	case "$arg" in
		--prefix=*) prefix="${arg#--prefix=}" ;;
		-h|--help) usage; exit 0 ;;
		*) echo "install.sh: unknown argument: $arg" >&2; usage >&2; exit 1 ;;
	esac
done

if [ -z "$prefix" ]; then
	usage
	exit 0
fi

case "$prefix" in
	"~") prefix="$HOME" ;;
	"~/"*) prefix="$HOME/${prefix#\~/}" ;;
esac

here=$(cd "$(dirname "$0")" && pwd)
target="${CARGO_TARGET_DIR:-$here/target}/release"
binary="$target/bootrgb"
gui="$target/bootrgb-gtk"
gui_data="$here/crates/bootrgb-gtk/data"

if [ ! -x "$binary" ]; then
	echo "install.sh: $binary not found; build it first with: cargo build --release" >&2
	exit 1
fi

existing="$prefix"
while [ ! -e "$existing" ]; do
	existing=$(dirname "$existing")
done

if [ ! -w "$existing" ] && [ "$(id -u)" -ne 0 ]; then
	echo "install.sh: $prefix is not writable; installing there needs elevated privileges." >&2
	echo "install.sh: run it again with sudo or doas." >&2
	exit 1
fi

# Copies $1 to $2 with mode $3, replacing /usr/bin/ paths (and the bare
# command of the desktop file) with the prefix
install_file() {
	mkdir -p "$(dirname "$2")"
	sed -e "s|/usr/bin/bootrgb|$prefix/bin/bootrgb|g" \
		-e "s|^Exec=bootrgb-gtk|Exec=$prefix/bin/bootrgb-gtk|" "$1" > "$2.tmp"
	chmod "$3" "$2.tmp"
	mv "$2.tmp" "$2"
}

# Copies the executable $1 to $2
install_binary() {
	mkdir -p "$(dirname "$2")"
	cp "$1" "$2.tmp"
	chmod 755 "$2.tmp"
	mv "$2.tmp" "$2"
}

install_binary "$binary" "$prefix/bin/bootrgb"

if [ -x "$gui" ]; then
	install_binary "$gui" "$prefix/bin/bootrgb-gtk"
	install_file "$gui_data/org.bootrgb.BootRGB.desktop" \
		"$prefix/share/applications/org.bootrgb.BootRGB.desktop" 644
	install_file "$gui_data/org.bootrgb.BootRGB.metainfo.xml" \
		"$prefix/share/metainfo/org.bootrgb.BootRGB.metainfo.xml" 644
	install_file "$gui_data/icons/hicolor/scalable/apps/org.bootrgb.BootRGB.svg" \
		"$prefix/share/icons/hicolor/scalable/apps/org.bootrgb.BootRGB.svg" 644
fi

install_file "$here/dinit/bootrgb" "$prefix/lib/dinit.d/bootrgb" 644
install_file "$here/dinit/bootrgb-sync" "$prefix/lib/dinit.d/bootrgb-sync" 644
install_file "$here/udev/60-bootrgb.rules" "$prefix/lib/udev/rules.d/60-bootrgb.rules" 644
install_file "$here/modules-load.d/bootrgb.conf" "$prefix/lib/modules-load.d/bootrgb.conf" 644
install_file "$here/elogind/system-sleep/bootrgb" "$prefix/lib/elogind/system-sleep/bootrgb" 755

for doc in README.md ARCHITECTURE.md NOTICE config.example.json bootrgb.default; do
	install_file "$here/$doc" "$prefix/share/doc/bootrgb/$doc" 644
done
install_file "$here/grub/bootrgb.cfg" "$prefix/share/doc/bootrgb/bootrgb.cfg" 644

echo "bootrgb installed into $prefix"
