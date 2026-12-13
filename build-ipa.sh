#!/bin/bash
# Build a TrollStore-installable IPA of TeslaFSD BLE on a Mac.
# Run from this directory:  ./build-ipa.sh
# Requirements: Xcode command line tools (xcodebuild) + ldid.
#   Install ldid:  brew install ldid
# No Apple developer account needed — the IPA is fake-signed with ldid -S,
# which is exactly what TrollStore re-signs with CoreTrust.

set -e
cd "$(dirname "$0")"

echo "==> 1/4  Clean"
rm -rf build
mkdir -p build

echo "==> 2/4  xcodebuild (generic iOS device, no code signing)"
xcodebuild \
  -project TeslaFSD-BLE.xcodeproj \
  -scheme TeslaFSD-BLE \
  -configuration Release \
  -destination 'generic/platform=iOS' \
  -derivedDataPath build/DerivedData \
  CODE_SIGNING_ALLOWED=NO \
  CODE_SIGNING_REQUIRED=NO \
  CODE_SIGN_IDENTITY="" \
  PROVISIONING_PROFILE_SPECIFIER="" \
  build

APP="$(find build/DerivedData/Build/Products/Release-iphoneos -name 'TeslaFSD-BLE.app' -type d | head -1)"
if [ -z "$APP" ]; then
  echo "ERROR: .app not found"; exit 1
fi
echo "    APP = $APP"

echo "==> 3/4  Fake-sign with ldid (TrollStore style)"
if ! command -v ldid >/dev/null 2>&1; then
  echo "ERROR: ldid not found. Install with: brew install ldid"; exit 1
fi
# Sign the main executable inside the .app ( entitlements = none -> ad-hoc fake sig )
ldid -S "$APP/TeslaFSD-BLE"

echo "==> 4/4  Pack IPA"
rm -rf build/ipa
mkdir -p build/ipa/Payload
cp -R "$APP" build/ipa/Payload/
cd build/ipa
zip -qry ../TeslaFSD-BLE.ipa Payload
cd ../..

IPA="build/TeslaFSD-BLE.ipa"
echo ""
echo "DONE: $IPA"
ls -lh "$IPA"
echo ""
echo "Install: AirDrop / Files to iPhone -> open with TrollStore -> Install"
