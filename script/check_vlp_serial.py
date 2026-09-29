#!/usr/bin/python3
"""Read raw ADC bytes with the Windows-tested 115200/8N1, DTR on, RTS off."""
import argparse
import time
import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0')
    parser.add_argument('--seconds', type=float, default=5.0)
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    device = serial.Serial(port=None, baudrate=115200, bytesize=8,
                           parity='N', stopbits=1, timeout=0.2,
                           xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
    device.dtr = True
    device.rts = False
    device.port = args.port
    try:
        device.open()
        print(f'Opened {args.port}: 115200 8N1, DTR=on RTS=off', flush=True)
        deadline = time.monotonic() + args.seconds
        total = 0
        preview = bytearray()
        while time.monotonic() < deadline:
            chunk = device.read(4096)
            total += len(chunk)
            preview.extend(chunk[:max(0, 300 - len(preview))])
        print(f'Received {total} bytes in {args.seconds:g} seconds')
        print(f'Preview: {bytes(preview)!r}')
    finally:
        device.close()


if __name__ == '__main__':
    main()
