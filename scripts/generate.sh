#!/usr/bin/env bash
# Regenerates the committed language bindings under generated/ from schema/.
# Run after every schema change and commit schema/ together with generated/
# in the same commit; consumers (vr_system, igris_c_teleop) only move their
# submodule pin and never run flatc themselves.
#
# flatc is version-pinned: vr_system vendors the flatbuffers C++ runtime at
# the same tag and the generated headers static_assert the version, so a
# mismatched flatc produces bindings that fail to compile there.
#
# Which flatc runs:
#   1. $FLATC when set (must be the pinned version, else the script fails);
#   2. else flatc on PATH when it is the pinned version;
#   3. else the official release binary (linux x86_64), downloaded once into
#      ${XDG_CACHE_HOME:-~/.cache}/vr_link and checked against FLATC_SHA256.
# A flatc bump changes FLATC_VERSION, FLATC_SHA256 and the flatbuffers runtime
# of vr_system in the same change.
set -euo pipefail

FLATC_VERSION="25.12.19"
FLATC_ASSET="Linux.flatc.binary.g++-13.zip"
FLATC_SHA256="9f87066dc5dfa7fe02090b55bab5f3e55df03e32c9b0cdf229004ade7d091039"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

has_pinned_version() {
    local output
    output="$("$1" --version 2>/dev/null)" || return 1
    [[ "$output" == *"$FLATC_VERSION"* ]]
}

fetch_flatc() {
    local cache_dir="${XDG_CACHE_HOME:-$HOME/.cache}/vr_link/flatc-$FLATC_VERSION"
    local binary="$cache_dir/flatc"
    if [[ -x "$binary" ]] && has_pinned_version "$binary"; then
        echo "$binary"
        return
    fi
    if [[ "$(uname -s)-$(uname -m)" != "Linux-x86_64" ]]; then
        echo "error: no flatc $FLATC_VERSION found and the download covers linux x86_64 only;" \
            "point FLATC at a flatc $FLATC_VERSION" >&2
        exit 1
    fi
    # '+' must be percent-encoded in the release URL.
    local url="https://github.com/google/flatbuffers/releases/download/v$FLATC_VERSION/${FLATC_ASSET//+/%2B}"
    local work
    work="$(mktemp -d)"
    echo "Downloading flatc $FLATC_VERSION from $url" >&2
    curl -fsSL -o "$work/flatc.zip" "$url"
    if ! echo "$FLATC_SHA256  $work/flatc.zip" | sha256sum --check --status; then
        echo "error: checksum mismatch for $url (expected sha256 $FLATC_SHA256)" >&2
        rm -rf "$work"
        exit 1
    fi
    unzip -q "$work/flatc.zip" flatc -d "$work"
    mkdir -p "$cache_dir"
    install -m 0755 "$work/flatc" "$binary"
    rm -rf "$work"
    echo "$binary"
}

if [[ -n "${FLATC:-}" ]]; then
    if ! has_pinned_version "$FLATC"; then
        echo "error: need flatc $FLATC_VERSION, got: $("$FLATC" --version 2>&1 || true)" >&2
        echo "       (must match the flatbuffers runtime pinned by consumers)" >&2
        exit 1
    fi
elif command -v flatc >/dev/null && has_pinned_version flatc; then
    FLATC="flatc"
else
    FLATC="$(fetch_flatc)"
fi
echo "Using $FLATC ($("$FLATC" --version))"

# C++: one header per file, the uplink and downlink headers include the common
# one. Python: uplink and downlink both define Message and Packet, so each gets
# its own module, and --gen-all copies the common types into both (without it
# the modules reference an undefined Pose).
"$FLATC" --cpp \
    -o "$REPO_ROOT/generated/cpp" \
    "$REPO_ROOT/schema/vr_link_common.fbs" \
    "$REPO_ROOT/schema/vr_link_uplink.fbs" \
    "$REPO_ROOT/schema/vr_link_downlink.fbs"
"$FLATC" --python --gen-onefile --gen-all \
    -o "$REPO_ROOT/generated/python" \
    "$REPO_ROOT/schema/vr_link_uplink.fbs"
"$FLATC" --python --gen-onefile --gen-all \
    -o "$REPO_ROOT/generated/python" \
    "$REPO_ROOT/schema/vr_link_downlink.fbs"
echo "Regenerated generated/cpp/vr_link_{common,uplink,downlink}_generated.h and" \
    "generated/python/vr_link_{uplink,downlink}_generated.py"
