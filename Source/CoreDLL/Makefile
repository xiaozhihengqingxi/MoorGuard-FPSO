# MoorGuard-FPSO Core Algorithm Library & Test Harness Makefile
# Toolchain: 32-bit MinGW GCC (matches LabVIEW 2024 32-bit CLFN __cdecl ABI)

CC      := gcc
CFLAGS  := -std=gnu99 -O2 -Wall -Wextra
LDFLAGS := -lm

DLL_OUT  := MoorGuardCore.dll
TEST_BIN := ../../Tests/fn_harness.exe

.PHONY: all dll test clean

all: dll

dll: MoorGuardCore.c MoorGuardCore.h
	$(CC) $(CFLAGS) -shared -static-libgcc MoorGuardCore.c -o $(DLL_OUT) $(LDFLAGS)
	cp $(DLL_OUT) ../CoreLib/$(DLL_OUT)

test: ../../Tests/fn_harness.c
	$(CC) $(CFLAGS) ../../Tests/fn_harness.c -o $(TEST_BIN) $(LDFLAGS)
	cd ../../Tests && ./fn_harness.exe

clean:
	rm -f $(TEST_BIN)
