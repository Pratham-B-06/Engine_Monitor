#!/usr/bin/env python3
"""Engine monitor terminal viewer. Reads STM32 USART1 frames, prints live values, sends PWM.
Usage:  python3 monitor.py /dev/ttyACM0        (pip install pyserial)
Type a number 0-100 + Enter to set motor PWM %, 'q' to quit.
Uses the Nucleo's own USB cable (ST-LINK virtual COM port). No adapter needed.
"""
import sys, struct, threading, time, serial

def crc8(b):
    c = 0
    for x in b:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c

def frame(fid, data):
    body = struct.pack(">H", fid) + data.ljust(8, b"\0")
    return b"\xA5" + body + bytes([crc8(body)])

st = dict(rms=0, freq=0, rpm=0, amp=0, temp=None, flags=0, base=0, tach=0, miss=0, i2c=0)

def handle(fid, d):
    if fid == 0x0100:
        r, f, rpm, a = struct.unpack("<HHHH", d)
        st.update(rms=r/1000, freq=f/100, rpm=rpm, amp=a/1000)
    elif fid == 0x0101:
        t, valid = struct.unpack("<hB", d[:3])
        st["temp"] = t/100 if valid else None
    elif fid == 0x01FF:
        fl, bp, tach, miss, e = struct.unpack("<BBHHH", d)
        st.update(flags=fl, base=bp, tach=tach, miss=miss, i2c=e)
        show()

def show():
    f = st["flags"]
    t = "  --  " if st["temp"] is None else f"{st['temp']:5.1f}C"
    alarms = ("VIB! " if f & 1 else "") + ("TEMP! " if f & 2 else "") + ("SENSOR-FAULT " if f & 16 else "")
    base = "base OK" if f & 4 else f"learning {st['base']:3d}%"
    err = tach_err()
    print(f"RPM {st['rpm']:5d} | tach {st['tach']:5d} {err} | f {st['freq']:6.2f}Hz | "
          f"rms {st['rms']:.3f}g | 1x {st['amp']:.3f}g | T {t} | {base} | "
          f"miss {st['miss']} i2c {st['i2c']} | {alarms}")

def tach_err():
    if st["tach"] and st["rpm"]:
        return f"({(st['rpm']-st['tach'])*100/st['tach']:+.1f}%)"
    return "      "

def reader(ser):
    buf = bytearray()
    while True:
        buf += ser.read(64)
        while len(buf) >= 12:
            if buf[0] != 0xA5:
                del buf[0]; continue
            if crc8(buf[1:11]) == buf[11]:
                handle((buf[1] << 8) | buf[2], bytes(buf[3:11]))
                del buf[:12]
            else:
                del buf[0]

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    ser = serial.Serial(port, 115200, timeout=0.1)
    threading.Thread(target=reader, args=(ser,), daemon=True).start()
    print("Connected. Type PWM 0-100 + Enter, q to quit.")
    for line in sys.stdin:
        s = line.strip()
        if s == "q":
            break
        if s.isdigit() and 0 <= int(s) <= 100:
            ser.write(frame(0x0200, bytes([int(s)])))
            print(f">> PWM {s}% (baseline relearns ~30 s)")
    ser.write(frame(0x0200, bytes([0])))

if __name__ == "__main__":
    main()
