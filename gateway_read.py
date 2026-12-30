"""Read one five-node CC snapshot. No enable, register change, or motion command."""
import argparse
import re
import socket
import time

REQUEST = "".join(f"TX,7FF,{n:02X}00CC0000000000\n" for n in range(1, 6)).encode("ascii")


def snapshot(write, read, timeout=2.0):
    results = {}
    data = bytearray()
    start = time.monotonic()
    size = write(REQUEST)
    if size is not None and size != len(REQUEST):
        raise IOError("Incomplete write")
    while time.monotonic() - start < timeout:
        chunk = read()
        if chunk is None:
            raise ConnectionError("Connection closed")
        data.extend(chunk)
        if len(data) > 8192:
            raise ValueError("Unterminated response")
        while b"\n" in data:
            line, _, data = data.partition(b"\n")
            line = bytes(line).strip()
            if line.startswith(b"ERR"):
                raise RuntimeError(line.decode("ascii", errors="replace"))
            if not line.startswith(b"RX,"):
                continue  # Ignore startup text. Never echo USB credentials.
            m = re.fullmatch(rb"RX,01([1-5]),([0-9A-Fa-f]{16})", line)
            if not m:
                raise ValueError("Malformed feedback")
            node = int(m[1])
            d = bytes.fromhex(m[2].decode("ascii"))
            if node in results or (d[0] & 15) != node:
                raise ValueError("Duplicate or mismatched feedback node")
            results[node] = line.decode("ascii")
            if len(results) == 5:
                return [results[n] for n in range(1, 6)]
    raise TimeoutError("Missing feedback: " + str(sorted(set(range(1, 6)) - results.keys())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    ports = parser.add_mutually_exclusive_group(required=True)
    ports.add_argument("--tcp", metavar="BOARD_IP")
    ports.add_argument("--serial", metavar="COM_PORT")
    args = parser.parse_args()
    if args.tcp:
        with socket.create_connection((args.tcp, 5090), timeout=3) as conn:
            conn.settimeout(.1)

            def read():
                try:
                    return conn.recv(512) or None
                except socket.timeout:
                    return b""
            rows = snapshot(conn.sendall, read)
    else:
        import serial
        with serial.Serial(args.serial, 115200, timeout=.1, write_timeout=.5) as port:
            port.reset_input_buffer()
            rows = snapshot(port.write, lambda: port.read(max(1, port.in_waiting)))
    print("\n".join(rows))


if __name__ == "__main__":
    main()
