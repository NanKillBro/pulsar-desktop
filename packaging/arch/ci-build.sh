#!/usr/bin/env bash
set -euo pipefail

# Runs inside an archlinux:base-devel Docker container invoked by GitHub Actions.
# Expects:
#   /work           - checked-out pulsar-desktop source tree
#   /cache/cargo    - cached CARGO_HOME
#   /cache/target   - cached CARGO_TARGET_DIR
#   /out            - output directory for the finished .pkg.tar.zst
#   PULSAR_PKGVER   - Arch-valid pkgver (no hyphens)
#   PULSAR_APP_VERSION - Semver string passed to bump-version.mjs
#   HOST_UID / HOST_GID - owner for output files & caches

pacman -Syu --noconfirm --needed \
  git curl unzip file patchelf \
  rust cargo cmake clang ninja pkgconf \
  webkit2gtk-4.1 gtk3 librsvg openssl libayatana-appindicator \
  gstreamer gst-plugins-base gst-plugins-good gst-plugins-bad \
  gst-plugin-pipewire gst-plugin-va \
  ffmpeg mpv \
  alsa-lib libpulse pipewire dbus systemd-libs \
  wayland wayland-protocols libxkbcommon libx11 libxext libxrandr \
  libxcursor libxi libxfixes libxss libxtst libdrm mesa libglvnd

# Create a non-root user for makepkg
useradd -m -s /bin/bash builder

# Stage a clean writable copy of the repo + PKGBUILD for builder
mkdir -p /build/pkg /build/src /cache/cargo /cache/target /out
cp -a /work/. /build/src/
cp /work/packaging/arch/PKGBUILD /work/packaging/arch/pulsar-desktop.install /build/pkg/
chown -R builder:builder /build /cache/cargo /cache/target /out

# Install bun for builder
su - builder -c 'curl -fsSL https://bun.sh/install | bash'

# Build Arch package with makepkg
su - builder -c "
  set -euo pipefail
  export PATH=\"\$HOME/.bun/bin:\$PATH\"
  export CARGO_HOME=/cache/cargo
  export CARGO_TARGET_DIR=/cache/target
  export PULSAR_SRC_DIR=/build/src
  export PULSAR_PKGVER='${PULSAR_PKGVER}'
  export PULSAR_APP_VERSION='${PULSAR_APP_VERSION}'
  export PKGDEST=/out
  cd /build/pkg
  makepkg -f --noconfirm
"

# Verify built binaries link cleanly against Arch libraries
PKG="$(ls -1t /out/pulsar-desktop-*.pkg.tar.* | head -n1)"
echo "Built package: ${PKG}"
VDIR="$(mktemp -d)"
tar --zstd -xf "${PKG}" -C "${VDIR}" usr/bin/pulsar usr/lib/Pulsar/resources/pulsar-render
if ldd "${VDIR}/usr/bin/pulsar" "${VDIR}/usr/lib/Pulsar/resources/pulsar-render" | grep -q "not found"; then
  echo "ERROR: Missing shared library in built binaries!" >&2
  ldd "${VDIR}/usr/bin/pulsar" "${VDIR}/usr/lib/Pulsar/resources/pulsar-render" | grep "not found" >&2
  exit 1
fi
rm -rf "${VDIR}"

# Generate SHA256 checksum
(cd /out && sha256sum "$(basename "${PKG}")" > SHA256SUMS.txt)

# Restore host ownership so GitHub Actions runner can cache and upload files
if [ -n "${HOST_UID:-}" ] && [ -n "${HOST_GID:-}" ]; then
  chown -R "${HOST_UID}:${HOST_GID}" /out /cache/cargo /cache/target
fi
