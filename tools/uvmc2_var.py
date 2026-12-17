#!/usr/bin/env python3
"""uvmc2_var.py -- read or write a running game's variables by name, over its USB monitor.

    uvmc2_var.py game.elf NAME            print it (as int32 and as float)
    uvmc2_var.py game.elf NAME=VALUE ...  write: an int, or a float if VALUE has a '.'

The game must be built with UVM2_USB_MONITOR=1 and the variable must be a global (nm finds
its address in the ELF; the ELF must be the one running). The monitor writes SRAM only, at
most 64 bytes a line: 4 here. Why: the console's buttons stop answering at times on the UVMC2
(cause open), and a test can be driven from here instead (tramos, 2026-12-17)."""
import struct, subprocess, sys
sys.path.insert(0, __import__('os').path.dirname(__file__))
from uvmc2 import connect


def symbols(elf):
    out = subprocess.run(['arm-none-eabi-nm', elf], capture_output=True, text=True, check=True).stdout
    return {f[2]: int(f[0], 16) for f in (l.split() for l in out.splitlines()) if len(f) == 3}


def ask(port, cmd):
    port.write(cmd + '\n')
    while True:
        l = port.line(3)
        if l is None:
            sys.exit(f'no answer to: {cmd}')
        if not l.startswith('!'):
            return l


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    syms = symbols(sys.argv[1])
    c = connect(10)
    if not c:
        sys.exit('no game with the monitor on USB')
    port, _ = c
    try:
        for arg in sys.argv[2:]:
            name, _, val = arg.partition('=')
            if name not in syms:
                sys.exit(f'{name}: not in {sys.argv[1]}')
            a = syms[name]
            if val:
                raw = struct.pack('<f', float(val)) if '.' in val else struct.pack('<i', int(val, 0))
                r = ask(port, f'w {a:x} {raw.hex()}')
                if r != 'OK':
                    sys.exit(f'{name}: {r}')
            r = ask(port, f'r {a:x} 4')
            b = bytes.fromhex(r.strip())
            print(f'{name} = {struct.unpack("<i", b)[0]}  ({struct.unpack("<f", b)[0]:g} as float)')
    finally:
        port.close()


if __name__ == '__main__':
    main()
