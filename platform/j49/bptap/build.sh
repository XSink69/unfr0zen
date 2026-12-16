#!/bin/sh
# Builds OUT/bptap.ko, the read-only copy of the gen 2's backplate UART that
# nestlocal carries, and, where zig is installed, OUT/bplog, which prints the
# frames it copies. The module builds in the Docker volume
# platform/j49/kernel.sh leaves its built kernel in, with the same compiler,
# so its symbol versions and vermagic are the units' own; bplog is static
# against musl with zig, as busybox.sh builds busybox. The module is skipped
# when it is newer than this script, its source and OUT/uImage.
#
#     platform/j49/bptap/build.sh OUT
set -eu

[ $# -eq 1 ] || {
    echo "usage: $0 OUT" >&2
    exit 2
}
dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$1"
out=$(CDPATH= cd -- "$1" && pwd)
command -v docker >/dev/null || {
    echo "bptap.ko builds in Docker, which is missing." >&2
    exit 1
}

if [ -f "$out/bptap.ko" ] && [ "$out/bptap.ko" -nt "$0" ] && [ "$out/bptap.ko" -nt "$dir/bptap.c" ] &&
    { [ ! -f "$out/uImage" ] || [ "$out/bptap.ko" -nt "$out/uImage" ]; }; then
    echo "$out/bptap.ko is up to date"
else
    build_module=1
fi
image=ubuntu@sha256:64483f3496c1373bfd55348e88694d1c4d0c9b660dee6bfef5e12f43b9933b30
volume=unfr0zen-j49-kernel
if [ -n "${build_module:-}" ]; then
    if ! docker volume inspect "$volume" >/dev/null 2>&1 ||
        ! docker run --rm -v "$volume:/vol" "$image" test -f /vol/out/Module.symvers; then
        echo "No built j49 kernel in Docker volume $volume. Build it first:" >&2
        echo "    rm -f build/j49/uImage && platform/j49/kernel.sh build/j49" >&2
        exit 1
    fi
    docker run --rm -v "$volume:/vol" -v "$out:/out" -v "$dir/bptap.c:/bptap/bptap.c:ro" "$image" sh -ec '
    apt-get update -qq > /dev/null
    apt-get install -y -qq gcc-arm-linux-gnueabihf make > /dev/null 2>&1
    rm -rf /vol/bptap
    mkdir -p /vol/bptap
    cp /bptap/bptap.c /vol/bptap/
    echo "obj-m := bptap.o" > /vol/bptap/Kbuild
    make -C /vol/src/linux O=/vol/out ARCH=arm CROSS_COMPILE=arm-linux-gnueabihf- M=/vol/bptap modules \
        > /vol/bptap/make.log 2>&1 || { tail -n 40 /vol/bptap/make.log; exit 1; }
    cp /vol/bptap/bptap.ko /out/bptap.ko
    chown '"$(id -u):$(id -g)"' /out/bptap.ko'
    echo "Built $out/bptap.ko"
fi

if command -v zig >/dev/null 2>&1; then
    set -- zig cc
elif python3 -c 'import ziglang' 2>/dev/null; then
    set -- python3 -m ziglang cc
else
    echo "Skipping bplog: it needs zig"
    exit 0
fi
"$@" -target arm-linux-musleabihf -mcpu=generic+v7a -std=c11 -D_DEFAULT_SOURCE -Wall -Wextra -Werror -Os -s -static \
    "$dir/bplog.c" -o "$out/bplog"
echo "Built $out/bplog"
