#!/usr/bin/env bash
set -euo pipefail

# A separate, persistent profile prevents an unflagged ordinary Chrome
# process from swallowing this launch and ignoring the Bluetooth flag.
# Keep this directory stable so EXO recordings and permissions persist.
exo_profile_dir="${XDG_CONFIG_HOME:-$HOME/.config}/esp-exo-chrome"
mkdir -p "$exo_profile_dir"
exec /usr/bin/google-chrome-stable \
  --user-data-dir="$exo_profile_dir" \
  --enable-blink-features=WebBluetooth \
  --new-window \
  http://127.0.0.1:4174/exo
