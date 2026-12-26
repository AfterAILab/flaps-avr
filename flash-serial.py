# Flash a unit through its Optiboot bootloader (STK500v1 protocol), using a single connection.
# avrdude is too slow to take over here: the old program floods the line once the bootloader times out.
import os, select, sys, termios, time

PAGE = 128


class LostBootloader(Exception):
    pass


def load_hex(path):
    image = bytearray()
    for line in open(path):
        record = bytes.fromhex(line.strip()[1:])
        assert sum(record) & 0xFF == 0, "damaged hex file"
        count, address, kind = record[0], record[1] << 8 | record[2], record[3]
        if kind == 0:
            image.extend(b"\xff" * (address + count - len(image)))
            image[address:address + count] = record[4:4 + count]
        else:
            assert kind == 1, "unsupported hex record"
    assert 0 < len(image) <= 32256, "wrong size for this chip"
    return bytes(image) + b"\xff" * (-len(image) % PAGE)


def read(fd, count, timeout):
    data = b""
    deadline = time.time() + timeout
    while len(data) < count and select.select([fd], [], [], max(0, deadline - time.time()))[0]:
        data += os.read(fd, count - len(data))
    return data


def command(fd, message, reply_length=0):
    message += b"\x20"
    while message:
        select.select([], [fd], [], 1)
        message = message[os.write(fd, message):]
    reply = read(fd, reply_length + 2, 0.5)
    if len(reply) != reply_length + 2 or reply[:1] != b"\x14" or reply[-1:] != b"\x10":
        raise LostBootloader("unexpected reply " + reply[:8].hex())
    return reply[1:-1]


def wait_for_bootloader(fd, deadline):
    while time.time() < deadline:
        # After a reset, Optiboot blinks the LED for about 0.4 s and can hold only 3 bytes meanwhile. A second greeting in that
        # time would arrive cut short and make it quit, so send one and allow it time to answer.
        os.write(fd, b"\x30\x20")  # get sync
        received = b""
        answer_by = time.time() + 0.45
        while time.time() < answer_by:
            received = (received + read(fd, 64, 0.01))[-64:]
            if received.endswith(b"\x14\x10"):
                return
    sys.exit("No answer from the bootloader. Nothing more was written.")


def set_address(fd, address):
    word = address // 2
    command(fd, bytes([0x55, word & 0xFF, word >> 8]))


def flash(fd, image):
    signature = command(fd, b"\x75", 3)
    if signature != b"\x1e\x95\x0f":
        raise LostBootloader("unexpected signature " + signature.hex())
    print("ATmega328P found", flush=True)
    if image is None:
        print("Connection OK. Run again with 'write' to flash.")
        return
    length = bytes([PAGE >> 8, PAGE & 0xFF])
    pages = range(0, len(image), PAGE)
    print("Writing...", flush=True)
    for address in pages:
        set_address(fd, address)
        command(fd, b"\x64" + length + b"F" + image[address:address + PAGE])
    print("Verifying...", flush=True)
    for address in pages:
        set_address(fd, address)
        if command(fd, b"\x74" + length + b"F", PAGE) != image[address:address + PAGE]:
            sys.exit("VERIFY FAILED at byte %d. Run this again." % address)
    command(fd, b"\x51")  # leave programming mode
    print("DONE: %d bytes written and verified" % len(image))


port, hex_path, mode = sys.argv[1], sys.argv[2], sys.argv[3]
image = load_hex(hex_path) if mode == "write" else None
fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
attrs = termios.tcgetattr(fd)
attrs[0] = attrs[1] = attrs[3] = 0
attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
attrs[4] = attrs[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, attrs)
deadline = time.time() + 60
while True:
    print("Tap AVR RESET once now...", flush=True)
    wait_for_bootloader(fd, deadline)
    try:
        flash(fd, image)
        break
    except LostBootloader as error:
        print("Lost the bootloader (%s), trying again." % error, flush=True)
