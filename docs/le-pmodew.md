# PMODE/W-stubbed LE executables

An LE executable with a PMODE/W MZ stub (the shape that `upyle` writes for
ucpp386 and uc386) runs on the native LE loader of dosiz.  The loader reads
the LE header at the offset in MZ+0x3C.  It loads the objects and applies the
fixups.  Then it starts the program in 32-bit protected mode with flat
selectors.
The stub does not run.  The same file still runs on real DOS, where the stub
loads the image.

## Why the stub does not run

An earlier version of dosiz treated a stub with the text `PMODE/W` as a DOS
extender that must run itself.  Two things were wrong:

- The stub needs a raw-mode switch that dosiz does not emulate.  The stub
  reads the LE header (INT 21h AH=3Fh at the LE offset) and then the guest
  stops: no further INT 21h call, no output, exit code 0.
- A program started with a full host path got a DOS path
  (`C:\PRIVATE\TMP\...`).  dosiz could not map that path back to the host.
  Thus the stub printed `[PMODE/W]: Error Loading EXE!` and exited with 255.

Now only the stubs of DOS/4GW and DOS/16M are run as extenders.  Set
`DOSIZ_PMODEW_STUB=1` to run a PMODE/W stub as before (for debugging the
stub).

## INT 21h in 32-bit protected mode

INT 21h AH=09h (print `$`-terminated string) used DX for the address.  A
32-bit client passes the full flat pointer in EDX, so the call printed the
bytes at `DS:DX`, which is the real-mode interrupt table.  AH=09h now uses
the same addressing rule as the other calls (`dos_arg_addr`).

## Separating guest stderr from dosiz messages

dosiz prints its own messages on its stderr, and a guest write to handle 2
went to the same stream.  A harness cannot tell the two apart.  Set
`DOSIZ_STDERR_FILE=<path>`: guest writes to handle 2 then go to that file
(created and truncated at first use), and dosiz messages stay on stderr.

## Test

`tests/le_pmw.sh` runs `tests/LE_PMW.EXE` and checks stdout, the guest
stderr file and the exit code.  `tests/gen_le_pmw.py` makes `LE_PMW.EXE`.
That script needs nasm and the `upyle` package.  `make test` runs the test.
