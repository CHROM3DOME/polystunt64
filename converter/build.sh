#!/bin/sh
# Build ps64conv for Linux (x86_64, aarch64 static) and Windows x86_64 with Zig.
#   ./build.sh            -> ../bin/linux-x86_64/ps64conv, ../bin/linux-aarch64/ps64conv, ../bin/windows-x86_64/ps64conv.exe
# Requires: zig (https://ziglang.org) on PATH, or `pip install ziglang`.
# For a native-only build with your system compiler:
#   cc -O2 -o ps64conv ps64conv.c
set -eu
cd "$(dirname "$0")"

if command -v zig >/dev/null 2>&1; then
    ZIGCC="zig cc"
else
    ZIGCC="python3 -m ziglang cc"
fi

CFLAGS="-O2 -s -std=c11 -Wall -Wextra"

mkdir -p ../bin/linux-x86_64 ../bin/linux-aarch64 ../bin/windows-x86_64
$ZIGCC -target x86_64-linux-musl  $CFLAGS -static -o ../bin/linux-x86_64/ps64conv     ps64conv.c
$ZIGCC -target aarch64-linux-musl $CFLAGS -static -o ../bin/linux-aarch64/ps64conv    ps64conv.c
$ZIGCC -target x86_64-windows-gnu $CFLAGS         -o ../bin/windows-x86_64/ps64conv.exe ps64conv.c
rm -f ../bin/windows-x86_64/ps64conv.pdb
echo "built: ../bin/linux-x86_64/ps64conv ../bin/linux-aarch64/ps64conv ../bin/windows-x86_64/ps64conv.exe"
