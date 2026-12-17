#!/bin/bash
# Compare the machine code of two builds with addresses and the embedded build time masked.
#   compare_code.sh BUILD_DIR_A BUILD_DIR_B
# Prints "identical" when the two firmware.elf files disassemble to the same instructions, which proves
# a refactor changes nothing on that board; otherwise a diff summary. Run it per build variant (Sec+2,
# Sec+1, dry contact, encoder): a change can be identical on one and not another.
set -euo pipefail
A=$(find "$1" -name firmware.elf | head -1)
B=$(find "$2" -name firmware.elf | head -1)
# The objdump next to the compiler the build used (set OBJDUMP to override)
CC=$(find "$1" -name compile_commands.json | head -1 | xargs grep -m1 -oE "[^' \"]*-elf-g(cc|\+\+)" | head -1)
OD=${OBJDUMP:-${CC%-g*}-objdump}
[ -n "$A" ] && [ -n "$B" ] && [ -n "$OD" ] || { echo "missing elf or objdump" >&2; exit 2; }
dis() {
  # code sections only (.irom0.text/.text on ESP8266, .flash.text/.iram0.text on ESP32)
  local secs
  secs=$("$OD" -h "$1" | awk '$2 ~ /text$/ {printf " -j %s", $2}')
  # shellcheck disable=SC2086
  "$OD" -d --no-show-raw-insn $secs "$1" | grep -v 'file format' | sed -E 's/^ *[0-9a-f]+://; s/<[^>]*>//g; s/0x[0-9a-f]+/ADDR/g; s/(^|[^0-9a-zA-Z_])[0-9a-f]{5,}/\1ADDR/g' |
    grep -vE '[0-9]{4}-[0-9]{2}-[0-9]{2} [0-9]{2}:[0-9]{2}|^\s*:[0-9]{2} [-+][0-9]{4}'  # the build time string
}
if diff -q <(dis "$A") <(dis "$B") > /dev/null; then
  echo identical
else
  echo "different: $(diff <(dis "$A") <(dis "$B") | grep -c '^[<>]') changed lines"
  diff <(dis "$A") <(dis "$B") | head -40
  exit 1
fi
