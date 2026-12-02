#!/bin/bash
# Link one sketch at a flash origin and reject a binary that does not fit there.
# Usage: compile_image.sh <origin> <length> <sketch-dir> <output-dir>
set -euo pipefail

ORIGIN=$1
LENGTH=$2
SKETCH=$3
OUT=$4
ROOT=$(cd "$(dirname "$0")/.." && pwd)

: "${FQBN:?}"
: "${EEPROM_START:?}"
: "${PYTHON:?}"

mkdir -p "$OUT"

# The CAN driver is not part of the core. Use a local unzip of the staged
# library when it has not been installed with `make install-cli`.
CAN_ZIP="${CAN_LIB_ZIP:-$HOME/.arduino15/staging/libraries/RP2040PIO_CAN-0.0.6.zip}"
CAN_LIB="$ROOT/bin/libraries/RP2040PIO_CAN-0.0.6"
if [ ! -f "$CAN_LIB/src/RP2040PIO_CAN.h" ]; then
    if [ ! -f "$CAN_ZIP" ]; then
        echo "RP2040PIO_CAN is not installed and $CAN_ZIP is missing." >&2
        echo "Run: make install-cli" >&2
        exit 1
    fi
    mkdir -p "$ROOT/bin/libraries"
    "$PYTHON" -m zipfile -e "$CAN_ZIP" "$ROOT/bin/libraries"
fi

# EXTRA_DEFS adds -D flags for the bootloader test images. The application
# and the bootloader leave it empty.
EXTRA_DEFS="${EXTRA_DEFS:-}"

arduino-cli compile \
    --fqbn "$FQBN" \
    --clean \
    --output-dir "$OUT" \
    --library "$CAN_LIB" \
    --build-property "build.extra_flags=-DCOMPILE_FOR_RP2040 -DNDEBUG ${EXTRA_DEFS}" \
    --build-property "build.flash_length=$LENGTH" \
    --build-property "build.eeprom_start=$EEPROM_START" \
    --build-property "build.fs_start=$EEPROM_START" \
    --build-property "build.fs_end=$EEPROM_START" \
    --build-property "upload.maximum_size=$LENGTH" \
    --build-property "recipe.hooks.linking.prelink.1.pattern=$PYTHON \"$ROOT/tools/prep_link.py\" --template \"{runtime.platform.path}/lib/{build.chip}/memmap_default.ld\" --out \"{build.path}/memmap_default.ld\" --origin $ORIGIN --length {build.flash_length} --eeprom {build.eeprom_start} --fs-start {build.fs_start} --fs-end {build.fs_end} --ram {build.ram_length} --psram {build.psram_length}" \
    "$SKETCH"

"$PYTHON" - "$OUT" "$ORIGIN" "$LENGTH" <<'PY'
import pathlib, sys
out, origin, limit = sys.argv[1], sys.argv[2].lower(), int(sys.argv[3])
directory = pathlib.Path(out)
maps = list(directory.glob("*.map"))
bins = [path for path in directory.glob("*.bin") if not path.name.endswith(".signed")]
if len(maps) != 1 or len(bins) != 1:
    sys.exit("expected one map and one bin in %s, found %s %s" % (out, maps, bins))
text = maps[0].read_text(errors="replace").lower()
if origin not in text:
    sys.exit("linker map %s does not mention %s" % (maps[0], origin))
size = bins[0].stat().st_size
if size == 0 or size > limit:
    sys.exit("%s is %d bytes; the reservation is %d" % (bins[0].name, size, limit))
print("%s linked at %s, %d bytes" % (bins[0].name, origin, size))
PY
