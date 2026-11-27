#!/usr/bin/env python3
# Emits tests/LE_PMW.EXE: a PMODE/W-stubbed LE executable, the shape every
# ucpp386 / uc386 .exe has.  Needs nasm and the upyle package (github.com/
# avwohl/pyle).  The program is 32-bit flat and checks what a native LE run
# must get right:
#   - INT 21h AH=09 with the string pointer in EDX (not DX): prints
#     "pm32-ah09"
#   - INT 21h AH=40 to handle 2 with the pointer in EDX: "pm32-stderr"
#   - exit code 7 through AH=4Ch
# tests/le_pmw.sh runs it.
import subprocess, sys, tempfile, pathlib
import upyle

SRC = r"""
        bits 32
        section _TEXT use32 class=CODE
        global  _start
_start:
        mov     edx, msg
        mov     ah, 0x09
        int     0x21
        mov     ebx, 2
        mov     ecx, emsg_len
        mov     edx, emsg
        mov     ah, 0x40
        int     0x21
        mov     ax, 0x4C07
        int     0x21
        section _DATA use32 class=DATA
msg:    db "pm32-ah09", 13, 10, '$'
emsg:   db "pm32-stderr", 10
emsg_len equ $ - emsg
"""

out = pathlib.Path(__file__).resolve().parent / "LE_PMW.EXE"
with tempfile.TemporaryDirectory() as td:
    td = pathlib.Path(td)
    (td / "p.asm").write_text(SRC)
    subprocess.run(["nasm", "-f", "obj", str(td / "p.asm"), "-o", str(td / "p.obj")],
                   check=True)
    image = upyle.link([upyle.parse_omf(td / "p.obj")])
    stub = (upyle.STUB_DIR / "pmodew_stub.bin").read_bytes()
    upyle.write_le(image, stub, "_start", out)
print("wrote", out, out.stat().st_size, "bytes")
