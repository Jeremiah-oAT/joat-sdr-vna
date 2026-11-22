#!/bin/sh
# Builds the source tree for JoAT SDR on the NanoVNA-H: DiSlord's NanoVNA-D at the commit this port is based on,
# plus the JoAT changes. Result: ./jsdr (build with make there; see README.md).
# SPDX-License-Identifier: GPL-3.0-or-later
set -e
UPSTREAM=https://github.com/DiSlord/NanoVNA-D
COMMIT=794c04b9aabf7113cefd97616056a249b2112138
here=$(cd "$(dirname "$0")" && pwd)
cd "$here"
[ -d jsdr ] && { echo "jsdr already exists; remove it first to set up again"; exit 1; }
git clone "$UPSTREAM" jsdr
git -C jsdr checkout -q "$COMMIT"
git -C jsdr apply "$here/patches/joat-sdr.patch"
cp "$here"/src/* jsdr/
echo "Ready: $here/jsdr"
