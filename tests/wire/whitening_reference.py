"""Independent reference for wire's information-block sealing (docs/design/wire.md, Layouts).

Pure integer arithmetic and a bitwise CRC-32C, sharing no code with src/wire. It derives the
pinned vectors in tests/wire/test_info_block.cpp and test_control_frame.cpp. It first checks
that it reproduces the old fixed-stream vector exactly, then prints the vectors under the
current rule: the head (the first 9 content bytes) under the fixed stream, the body under a
stream keyed by the head.

    python -I tests/wire/whitening_reference.py
"""

MASK64 = (1 << 64) - 1
WHITENING_SEED = 0x57484954454E3031  # "WHITEN01"
HEAD_BYTES = 9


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


def reseal(old_hex):
    """A block pinned under the fixed-stream rule, resealed under the keyed rule."""
    old = list(bytes.fromhex(old_hex))
    n = len(old) - 4
    content = whiten_fixed(old[:n])
    key = crc32c(old[:n]) ^ int.from_bytes(bytes(old[n:]), "big")
    assert seal(content, key, whiten_fixed) == old
    return bytes(seal(content, key, whiten_keyed)).hex()


def reseal_with(old_hex, at, value):
    """reseal, with content byte `at` set to `value` before the keyed seal (same pair key)."""
    old = list(bytes.fromhex(old_hex))
    n = len(old) - 4
    content = whiten_fixed(old[:n])
    key = crc32c(old[:n]) ^ int.from_bytes(bytes(old[n:]), "big")
    assert seal(content, key, whiten_fixed) == old
    content[at] = value
    return bytes(content).hex(), bytes(seal(content, key, whiten_keyed)).hex()


def main():
    key = old_vector_key()
    print("zero stream, 16:", bytes(seal([0] * 16, 0, whiten_keyed)[:16]).hex())
    print("counting 16:    ", bytes(seal(list(range(16)), key, whiten_keyed)).hex())
    ten = list(range(10))
    print("counting 10, k0:", bytes(seal(ten, 0, whiten_keyed)).hex())
    print("  byte 8 = 9:   ", bytes(seal(ten[:8] + [9, 9], 0, whiten_keyed)).hex())
    connect = "53c3bc389d6ca30e7570e2dc3d9ce02415a596ed34546b965006911395a6aa72be14160ee805ebcb"
    print("Connect:        ", reseal(connect))
    # The Connect's waveform mask (content byte 19) as senders build it: DPSK and spread, bit 0
    # reserved.
    content, block = reseal_with(connect, 19, 0x0A)
    print("Connect content:", content)
    print("Connect, 0x0A:  ", block)
    print("descriptor:     ", reseal("5ac2be389d6ca30e752fb79434ff6824e30911a6"))


if __name__ == "__main__":
    main()
