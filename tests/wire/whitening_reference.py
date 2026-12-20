"""Independent reference for wire's information-block sealing (docs/design/wire.md, Layouts).

Pure integer arithmetic and a bitwise CRC-32C, sharing no code with src/wire. Derive the
directional and public seeds from the station names and version. Print the counting block,
controls and public Idents for both the version refusal tests and the current wire.

    python -I tests/wire/whitening_reference.py
"""

MASK64 = (1 << 64) - 1
WHITENING_SEED = 0x57484954454E3031  # "WHITEN01"
HEAD_BYTES = 9
WIRE_VERSION = 3


def splitmix64_next(state):
    """Returns (next state, output), as base/splitmix64.hpp's splitmix64Next."""
    state = (state + 0x9E3779B97F4A7C15) & MASK64
    z = state
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK64
    return state, z ^ (z >> 31)


def stream(seed, n):
    """n bytes of successive outputs from `seed`, each output's least significant byte first."""
    out, state = [], seed
    while len(out) < n:
        state, word = splitmix64_next(state)
        out += [(word >> (8 * i)) & 0xFF for i in range(8)]
    return out[:n]


def crc32c(data):
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x82F63B78 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def body_seed(head):
    """The seed becomes the splitmix64 output of seed XOR word, for each 8 head bytes (big-endian)."""
    seed = WHITENING_SEED
    for at in range(0, len(head), 8):
        word = int.from_bytes(bytes(head[at:at + 8]), "big")
        _, seed = splitmix64_next(seed ^ word)
    return seed


def whiten_fixed(content):
    return [a ^ b for a, b in zip(content, stream(WHITENING_SEED, len(content)))]


def whiten_keyed(content):
    head = content[:HEAD_BYTES]
    out = whiten_fixed(head)
    body = content[HEAD_BYTES:]
    return out + [a ^ b for a, b in zip(body, stream(body_seed(head), len(body)))]


def seal(content, key, whiten):
    body = whiten(content)
    crc = crc32c(body) ^ key
    return body + [(crc >> (24 - 8 * i)) & 0xFF for i in range(4)]


def old_vector_key():
    """The fixed-stream rule's pinned counting block, and the pair key it was sealed under."""
    old = bytes.fromhex("53c3bc8f45454af3d521bf9639a1ee2b1cc9b229")
    key = crc32c(old[:16]) ^ int.from_bytes(old[16:], "big")
    assert seal(list(range(16)), key, whiten_fixed) == list(old), "old vector not reproduced"
    return key


def low32(state):
    return splitmix64_next(state)[1] & 0xFFFFFFFF


def callsign_state(name):
    """FNV-1a over the 11-character field and SSID zero for the test stations."""
    state = 0xCBF29CE484222325
    for byte in name.encode("ascii").ljust(12, b"\0"):
        state = ((state ^ byte) * 0x100000001B3) & MASK64
    return state


def address(name):
    top = splitmix64_next(callsign_state(name))[1] >> 40
    return min(max(top, 1), 0xFFFFFE)


def packed_name(name):
    alphabet = "\0ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/"
    word = 0
    for char in name.ljust(11, "\0"):
        word = (word << 6) | alphabet.index(char)
    return (word << 14).to_bytes(10, "big")  # zero SSID and ten spare bits


def pair(version, sender, receiver):
    return low32(version << 48 | sender << 24 | receiver)


def called_key(direction):
    callee = low32(callsign_state("W1AW") ^ int.from_bytes(b"CALLEEKY", "big"))
    return low32(direction << 32 | callee)


def call_key(direction, domain, seq):
    tag = int.from_bytes(domain, "big")
    return low32(tag << 48 | called_key(direction) << 16 | seq)


def empty_ack(key):
    """ACK at group zero with no claims, CRC-24 over four whitened bytes."""
    content = bytes(whiten_fixed(bytes(4)))
    crc = 0xB704CE
    for byte in content:
        crc ^= byte << 16
        for _ in range(8):
            crc = ((crc << 1) ^ (0x864CFB if crc & 0x800000 else 0)) & 0xFFFFFF
    return content + ((crc ^ key) & 0xFFFFFF).to_bytes(3, "big")


def header(kind, seq, sender, receiver):
    return (bytes([kind]) + seq.to_bytes(2, "big") + sender.to_bytes(3, "big")
            + receiver.to_bytes(3, "big"))


def vectors(version):
    caller, callee = address("VE2ABC"), address("W1AW")
    forward = pair(version, caller, callee)
    reverse = pair(version, callee, caller)
    public = pair(version, 0, 0)
    seq = 0x0102
    fields = bytes([0x0A, 0, 0, 45])  # mask, rung, codewords, deaf-after
    long_call = header(0, seq, caller, callee) + packed_name("VE2ABC") + fields + bytes(13)
    short = header(10, seq, caller, callee) + fields + bytes([1, 0, 0])
    reply = header(11, seq, callee, caller) + bytes([1, 1, 80, 0, 17, 0, 0])
    descriptor = header(9, 0, caller, callee) + bytes([7, 2, 9, 1, 0x53, 0x88, 0])
    print(f"version {version}, pair {forward:08x}, reverse {reverse:08x}, public {public:08x}")
    print(f"called {called_key(forward):08x}, reply {called_key(reverse):08x}")
    data_key = call_key(forward, b"DK", seq)
    ack_key = call_key(reverse, b"AK", seq)
    print(f"DATA {data_key:08x}, ACK {ack_key:08x}")
    data = bytes.fromhex("84beef12345600800180000000")  # test_data_frame.cpp's partial frame
    print("DATA block", bytes(seal(data, data_key, whiten_keyed)).hex())
    print("ACK block", empty_ack(ack_key).hex())
    print("counting 16:", bytes(seal(range(16), forward, whiten_keyed)).hex())
    print("Connect content:", long_call.hex())
    for kind, content, key in (("Connect", long_call, called_key(forward)),
                               ("ShortConnect", short, called_key(forward)),
                               ("ShortConnectAck", reply, called_key(reverse)),
                               ("descriptor", descriptor, forward)):
        print(kind, bytes(seal(content, key, whiten_keyed)).hex())
    zero_reply = header(11, 0, callee, caller) + bytes([13, 70, 255, 3, 255, 0, 0])
    named_short = header(10, seq, caller, callee) + fields + bytes([0x81, 0, 0])
    named_reply = header(11, seq, callee, caller) + bytes([0x81, 1, 80, 0, 17, 0, 0])
    for kind, content, key in (("ShortConnectAck seq 0", zero_reply, called_key(reverse)),
                               ("ShortConnect naming Short", named_short, called_key(forward)),
                               ("ShortConnectAck naming Short", named_reply, called_key(reverse))):
        print(kind, bytes(seal(content, key, whiten_keyed)).hex())
    for peer in ("W1AW", "K1ABC"):
        ident = (header(2, 43760, caller, address(peer)) + packed_name("VE2ABC")
                 + packed_name(peer) + bytes(7))
        print(f"Ident to {peer}", bytes(seal(ident, public, whiten_keyed)).hex())


def main():
    assert crc32c(b"123456789") == 0xE3069283
    assert empty_ack(0).hex() == "53c2be8c5b8906"
    assert address("VE2ABC") == 0xB4DC2C and address("W1AW") == 0xEFFAA8
    assert pair(1, address("VE2ABC"), address("W1AW")) == old_vector_key()
    print("zero stream, 16:", bytes(seal([0] * 16, 0, whiten_keyed)[:16]).hex())
    ten = list(range(10))
    print("counting 10, k0:", bytes(seal(ten, 0, whiten_keyed)).hex())
    print("  byte 8 = 9:   ", bytes(seal(ten[:8] + [9, 9], 0, whiten_keyed)).hex())
    vectors(WIRE_VERSION - 1)
    vectors(WIRE_VERSION)


if __name__ == "__main__":
    main()
