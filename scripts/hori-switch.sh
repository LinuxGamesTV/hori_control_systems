#!/usr/bin/env bash

set_swap() {
  local state="$1"
  local quiet="${2:-0}"
  
  local found=0
  
  for f in /sys/bus/hid/drivers/hid-hori-control-systems/*0F0D:017A*/swap; do
    [ -e "$f" ] || continue

    found=1
    if [ -w "$f" ]; then
      echo "$state" > "$f"
    else
      echo "hori-switch: $f is not writable (check udev rules)" >&2
    fi
  done

  [ "$found" -eq 0 ] && [ "$quiet" -eq 0 ] && echo "hori-switch: HORI wheel sysfs attribute not found" >&2
}

trap 'set_swap off 1' EXIT
set_swap on

"$@"
