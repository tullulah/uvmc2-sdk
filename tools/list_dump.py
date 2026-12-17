#!/usr/bin/env python3
"""list_dump.py game.elf out.bin -- one frame's VIA command list from a running game, over USB.

The game must copy a frame's list into `enc_list` (enc_list_n commands) when `enc_dump` is set
(ENCAJE does). Writes the raw 3-byte commands, as the SDK's uvm2_exec reads them."""
import struct, sys, time
sys.path.insert(0, __import__('os').path.dirname(__file__))
from uvmc2 import connect
from uvmc2_var import symbols, ask

def main():
    elf, out = sys.argv[1], sys.argv[2]
    s = symbols(elf)
    port, _ = connect(10)
    try:
        ask(port, f"w {s['enc_dump']:x} {struct.pack('<i', 1).hex()}")
        for _ in range(50):
            time.sleep(0.05)
            if struct.unpack('<i', bytes.fromhex(ask(port, f"r {s['enc_dump']:x} 4").strip()))[0] == 0:
                break
        else:
            sys.exit('the game did not take the dump')
        n = struct.unpack('<I', bytes.fromhex(ask(port, f"r {s['enc_list_n']:x} 4").strip()))[0]
        data = b''
        a = s['enc_list']
        while len(data) < n * 3:
            k = min(48, n * 3 - len(data))
            data += bytes.fromhex(ask(port, f'r {a + len(data):x} {k}').strip())
        open(out, 'wb').write(data)
        print(f'{n} commands -> {out}')
    finally:
        port.close()

if __name__ == '__main__':
    main()
