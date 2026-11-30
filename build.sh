#!/bin/sh
# Builds QCARomeBT.kext next to this script.
set -e
cd "$(dirname "$0")"
SDK=${SDK:-MacKernelSDK}
python3 -I gen-firmware.py
rm -rf build QCARomeBT.kext; mkdir -p build QCARomeBT.kext/Contents/MacOS
cat > build/info.c <<'C'
#include <mach/mach_types.h>
extern kern_return_t _start(kmod_info_t *, void *);
extern kern_return_t _stop(kmod_info_t *, void *);
KMOD_EXPLICIT_DECL(local.hackintosh.QCARomeBT, "0.1.0", _start, _stop)
__private_extern__ kmod_start_func_t *_realmain = 0;
__private_extern__ kmod_stop_func_t *_antimain = 0;
__private_extern__ int _kext_apple_cc = __APPLE_CC__;
C
F="-arch x86_64 -mmacosx-version-min=12.0 -O2 -mkernel -nostdinc -fno-stack-protector -fno-stack-check -DKERNEL -DKERNEL_PRIVATE -D__KERNEL__ -DDRIVER_PRIVATE -DAPPLE -DNeXT -I$SDK/Headers -Wall"
xcrun clang $F -c build/info.c -o build/info.o
xcrun clang++ $F -std=c++17 -fapple-kext -fno-exceptions -fno-rtti -Wno-inconsistent-missing-override -c QCARomeBT.cpp -o build/kext.o
xcrun clang++ -arch x86_64 -mmacosx-version-min=12.0 -static -nostdlib -Xlinker -kext build/info.o build/kext.o $SDK/Library/x86_64/libkmod.a $SDK/Library/universal/libkmodc++.a -o QCARomeBT.kext/Contents/MacOS/QCARomeBT
cp Info.plist QCARomeBT.kext/Contents/
