#!/usr/bin/env bash
# Rebuilds esp32/c6_firmware/esp_hosted_c6.bin: the ESP-Hosted firmware for the board's
# ESP32-C6 Wi-Fi chip, which the P4 firmware carries and installs from the web page
# ("Update Wi-Fi chip"). Only needed when the esp_hosted version in main/idf_component.yml
# changes; the repository already has a built copy.
#
# Usage (ESP-IDF environment active, e.g. after ". ~/esp/esp-idf/export.sh"):
#   tools/build_c6_firmware.sh            # version = the esp_hosted the P4 build uses
#   tools/build_c6_firmware.sh 3.1.0      # or a given ESP-Hosted release
set -euo pipefail

here="$(cd "$(dirname "$0")/.." && pwd)"
version="${1:-}"
if [[ -z "$version" ]]; then
    lock="$here/dependencies.lock"
    if [[ -f "$lock" ]]; then
        version="$(awk '/^  espressif\/esp_hosted:/{f=1} f && /^    version:/{print $2; exit}' "$lock")"
    fi
fi
if [[ -z "$version" ]]; then
    echo "Give the ESP-Hosted version, e.g. $0 3.1.0 (or run idf.py build once first)" >&2
    exit 1
fi
command -v idf.py >/dev/null || { echo "Run . ~/esp/esp-idf/export.sh first" >&2; exit 1; }

work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
echo "Building ESP-Hosted $version for the ESP32-C6 in $work"
git clone -q --depth 1 --recursive --shallow-submodules -b "v$version" \
    https://github.com/espressif/esp-hosted-mcu.git "$work/esp_hosted"
cp="$work/esp_hosted/examples/wifi/sta/cp"
# Stamp the ESP-Hosted version into the app description, where the P4 reads it.
printf 'CONFIG_APP_PROJECT_VER_FROM_CONFIG=y\nCONFIG_APP_PROJECT_VER="%s"\n' "$version" >> "$cp/sdkconfig.defaults"
(cd "$cp" && idf.py set-target esp32c6 && idf.py build)

mkdir -p "$here/c6_firmware"
cp "$cp/build/eh_cp_wifi_sta.bin" "$here/c6_firmware/esp_hosted_c6.bin"
echo "$version" > "$here/c6_firmware/VERSION"
echo "Wrote c6_firmware/esp_hosted_c6.bin (ESP-Hosted $version). Rebuild and flash the P4 to carry it."
