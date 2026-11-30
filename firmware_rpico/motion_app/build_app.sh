#!/bin/sh
# Build the SmolMotion app: the simulator library (CMake target smol_sim_api, firmware_rpico/sim) and the Swift app, then the bundle build/SmolMotion.app.
# Use: ./build_app.sh [--open]
# littlefs: SIM_LITTLEFS_DIR, else firmware_rpico/build/_deps/littlefs-src of this checkout, else of the main checkout (git worktree).
# Signing: SIGN_IDENTITY (a codesign identity, or "-" for ad-hoc), else the first "Developer ID Application" identity of the keychain,
# else the first "Apple Development" identity, else ad-hoc. Hardened runtime. The script stops if the signature check fails.
set -e
cd "$(dirname "$0")"
APP=$(pwd)
SIM=$(cd ../sim && pwd)

if [ -z "$SIM_LITTLEFS_DIR" ] && [ ! -f "$SIM/../build/_deps/littlefs-src/lfs.c" ]; then
    COMMON=$(git -C "$SIM" rev-parse --path-format=absolute --git-common-dir 2>/dev/null || true)
    if [ -n "$COMMON" ] && [ -f "$(dirname "$COMMON")/firmware_rpico/build/_deps/littlefs-src/lfs.c" ]; then
        SIM_LITTLEFS_DIR="$(dirname "$COMMON")/firmware_rpico/build/_deps/littlefs-src"
    fi
fi
if [ -n "$SIM_LITTLEFS_DIR" ]; then
    cmake -S "$SIM" -B "$SIM/build" -DSIM_LITTLEFS_DIR="$SIM_LITTLEFS_DIR" > /dev/null
else
    cmake -S "$SIM" -B "$SIM/build" > /dev/null
fi
cmake --build "$SIM/build" -j

swift build -c release --package-path "$APP"
BIN=$(swift build -c release --package-path "$APP" --show-bin-path)

OUT="$APP/build/SmolMotion.app"
rm -rf "$OUT"
mkdir -p "$OUT/Contents/MacOS" "$OUT/Contents/Frameworks" "$OUT/Contents/Resources"
cp "$BIN/SmolMotion" "$OUT/Contents/MacOS/SmolMotion"
cp "$SIM/build/libsmol_sim_api.dylib" "$OUT/Contents/Frameworks/"
cat > "$OUT/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key><string>SmolMotion</string>
    <key>CFBundleIdentifier</key><string>local.smol-servo.SmolMotion</string>
    <key>CFBundleName</key><string>SmolMotion</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>1.0</string>
    <key>CFBundleVersion</key><string>1</string>
    <key>LSMinimumSystemVersion</key><string>26.0</string>
    <key>NSHighResolutionCapable</key><true/>
    <key>NSPrincipalClass</key><string>NSApplication</string>
    <key>SmolSimDir</key><string>$SIM</string>
</dict>
</plist>
PLIST
# signing: the nested library first, then the bundle (no --deep)
if [ -z "$SIGN_IDENTITY" ]; then
    IDS=$(security find-identity -v -p codesigning 2>/dev/null || true)
    SIGN_IDENTITY=$(echo "$IDS" | sed -n 's/.*"\(Developer ID Application: .*\)"/\1/p' | head -1)
    if [ -z "$SIGN_IDENTITY" ]; then
        SIGN_IDENTITY=$(echo "$IDS" | sed -n 's/.*"\(Apple Development: .*\)"/\1/p' | head -1)
    fi
fi
if [ -z "$SIGN_IDENTITY" ] || [ "$SIGN_IDENTITY" = "-" ]; then
    echo "warning: no signing identity, ad-hoc signature (the app runs only on this Mac)"
    SIGN_IDENTITY="-"
    # no hardened runtime: its library validation rejects an ad-hoc library (dlopen)
    SIGN_OPTS=""
else
    # the secure timestamp is necessary for notarization (Developer ID)
    SIGN_OPTS="--options runtime --timestamp"
fi
codesign --force --sign "$SIGN_IDENTITY" $SIGN_OPTS "$OUT/Contents/Frameworks/libsmol_sim_api.dylib"
codesign --force --sign "$SIGN_IDENTITY" $SIGN_OPTS --identifier local.smol-servo.SmolMotion "$OUT"
codesign --verify --strict --deep --verbose=2 "$OUT"
echo "signed with: $SIGN_IDENTITY"
echo "built $OUT"
if [ "$1" = "--open" ]; then
    open "$OUT"
fi
