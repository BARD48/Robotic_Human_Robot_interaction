"""A small QR code encoder (byte mode, versions 1-6, error correction L or M), no dependencies.

The robot has no QR library and may have no internet, so the OLED's link page draws its own code.
Follows ISO/IEC 18004 the way Project Nayuki's reference encoder does: data bits, Reed-Solomon
blocks, function patterns, zig-zag placement, the mask with the lowest penalty, format bits.
Versions 1-6 need no version-information blocks; an URL like http://192.168.77.2:8888 is version 2.

    matrix = encode("http://192.168.77.2:8888")   # list of rows, True = dark module
"""

# per version 1..6 (index 0 unused)
_ECC_PER_BLOCK = {"L": (0, 7, 10, 15, 20, 26, 18), "M": (0, 10, 16, 26, 18, 24, 16)}
_NUM_BLOCKS = {"L": (0, 1, 1, 1, 1, 1, 2), "M": (0, 1, 1, 1, 2, 2, 4)}
_ECL_FORMAT = {"L": 1, "M": 0}
_ALIGN = (None, [], [6, 18], [6, 22], [6, 26], [6, 30], [6, 34])
MAX_VERSION = 6


def _raw_codewords(ver):
    bits = (16 * ver + 128) * ver + 64
    if ver >= 2:
        n = ver // 7 + 2
        bits -= (25 * n - 10) * n - 55
    return bits // 8


def _data_codewords(ver, ecl):
    return _raw_codewords(ver) - _ECC_PER_BLOCK[ecl][ver] * _NUM_BLOCKS[ecl][ver]


# ---------------------------------------------------------------- Reed-Solomon over GF(256), 0x11D

def _gf_mul(x, y):
    z = 0
    for i in range(7, -1, -1):
        z = (z << 1) ^ ((z >> 7) * 0x11D)
        z ^= ((y >> i) & 1) * x
    return z


def _rs_divisor(degree):
    result = [0] * (degree - 1) + [1]
    root = 1
    for _ in range(degree):
        for j in range(degree):
            result[j] = _gf_mul(result[j], root)
            if j + 1 < degree:
                result[j] ^= result[j + 1]
        root = _gf_mul(root, 0x02)
    return result


def _rs_remainder(data, divisor):
    result = [0] * len(divisor)
    for b in data:
        factor = b ^ result.pop(0)
        result.append(0)
        for i, coef in enumerate(divisor):
            result[i] ^= _gf_mul(coef, factor)
    return result


def _add_ecc_and_interleave(data, ver, ecl):
    num_blocks = _NUM_BLOCKS[ecl][ver]
    ecc_len = _ECC_PER_BLOCK[ecl][ver]
    raw = _raw_codewords(ver)
    num_short = num_blocks - raw % num_blocks
    short_len = raw // num_blocks
    divisor = _rs_divisor(ecc_len)
    blocks, k = [], 0
    for i in range(num_blocks):
        n = short_len - ecc_len + (0 if i < num_short else 1)
        dat = list(data[k:k + n])
        k += n
        ecc = _rs_remainder(dat, divisor)
        if i < num_short:
            dat.append(0)  # placeholder, skipped when interleaving
        blocks.append(dat + ecc)
    out = []
    for i in range(len(blocks[0])):
        for j, blk in enumerate(blocks):
            if i != short_len - ecc_len or j >= num_short:
                out.append(blk[i])
    return out


# ---------------------------------------------------------------- the matrix

class _Matrix:
    def __init__(self, ver):
        self.size = ver * 4 + 17
        self.mod = [[False] * self.size for _ in range(self.size)]
        self.fn = [[False] * self.size for _ in range(self.size)]

    def set_fn(self, x, y, dark):
        self.mod[y][x] = dark
        self.fn[y][x] = True


def _draw_function_patterns(m, ver):
    s = m.size
    for i in range(s):
        m.set_fn(6, i, i % 2 == 0)
        m.set_fn(i, 6, i % 2 == 0)
    for cx, cy in ((3, 3), (s - 4, 3), (3, s - 4)):
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                x, y = cx + dx, cy + dy
                if 0 <= x < s and 0 <= y < s:
                    m.set_fn(x, y, max(abs(dx), abs(dy)) not in (2, 4))
    pos = _ALIGN[ver]
    n = len(pos)
    for i in range(n):
        for j in range(n):
            if (i == 0 and j == 0) or (i == 0 and j == n - 1) or (i == n - 1 and j == 0):
                continue
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    m.set_fn(pos[i] + dx, pos[j] + dy, max(abs(dx), abs(dy)) != 1)
    _draw_format_bits(m, "L", 0)  # reserves the format areas; redrawn at the end


def _draw_format_bits(m, ecl, mask):
    data = _ECL_FORMAT[ecl] << 3 | mask
    rem = data
    for _ in range(10):
        rem = (rem << 1) ^ ((rem >> 9) * 0x537)
    bits = (data << 10 | rem) ^ 0x5412
    bit = lambda i: (bits >> i) & 1 != 0
    s = m.size
    for i in range(0, 6):
        m.set_fn(8, i, bit(i))
    m.set_fn(8, 7, bit(6))
    m.set_fn(8, 8, bit(7))
    m.set_fn(7, 8, bit(8))
    for i in range(9, 15):
        m.set_fn(14 - i, 8, bit(i))
    for i in range(0, 8):
        m.set_fn(s - 1 - i, 8, bit(i))
    for i in range(8, 15):
        m.set_fn(8, s - 15 + i, bit(i))
    m.set_fn(8, s - 8, True)  # the dark module


def _draw_codewords(m, data):
    s = m.size
    i = 0
    right = s - 1
    while right >= 1:
        if right == 6:
            right = 5
        for vert in range(s):
            for j in range(2):
                x = right - j
                upward = ((right + 1) & 2) == 0
                y = s - 1 - vert if upward else vert
                if not m.fn[y][x] and i < len(data) * 8:
                    m.mod[y][x] = (data[i >> 3] >> (7 - (i & 7))) & 1 != 0
                    i += 1
        right -= 2


_MASKS = (
    lambda x, y: (x + y) % 2 == 0,
    lambda x, y: y % 2 == 0,
    lambda x, y: x % 3 == 0,
    lambda x, y: (x + y) % 3 == 0,
    lambda x, y: (x // 3 + y // 2) % 2 == 0,
    lambda x, y: x * y % 2 + x * y % 3 == 0,
    lambda x, y: (x * y % 2 + x * y % 3) % 2 == 0,
    lambda x, y: ((x + y) % 2 + x * y % 3) % 2 == 0,
)


def _apply_mask(m, mask):
    f = _MASKS[mask]
    for y in range(m.size):
        for x in range(m.size):
            if not m.fn[y][x] and f(x, y):
                m.mod[y][x] = not m.mod[y][x]


def _penalty(mod):
    """ISO 18004 penalty rules N1-N4 (the score only picks a mask; every mask decodes)."""
    s = len(mod)
    score = 0
    lines = [row for row in mod] + [[mod[y][x] for y in range(s)] for x in range(s)]
    finder = (True, False, True, True, True, False, True)
    for line in lines:
        run, prev = 0, None
        for v in line:
            if v == prev:
                run += 1
            else:
                if run >= 5:
                    score += run - 2
                run, prev = 1, v
        if run >= 5:
            score += run - 2
        padded = [False] * 4 + list(line) + [False] * 4
        for i in range(len(padded) - 6):
            if tuple(padded[i:i + 7]) == finder:
                before = padded[max(0, i - 4):i]
                after = padded[i + 7:i + 11]
                if (len(before) == 4 and not any(before)) or (len(after) == 4 and not any(after)):
                    score += 40
    for y in range(s - 1):
        for x in range(s - 1):
            c = mod[y][x]
            if c == mod[y][x + 1] == mod[y + 1][x] == mod[y + 1][x + 1]:
                score += 3
    dark = sum(v for row in mod for v in row)
    total = s * s
    k = (abs(dark * 20 - total * 10) + total - 1) // total - 1
    score += k * 10
    return score


def encode(text, ecl="L", mask=None):
    """Rows of booleans (True = dark) for text, in the smallest version 1-6 that holds it at ecl.
    ecl is the lowest error correction wanted; L is raised to M when M fits the same version.
    mask: 0-7 to force a mask (tests), else the one with the lowest penalty."""
    data = text.encode("utf-8")
    need = 4 + 8 + 8 * len(data)
    ver = None
    for v in range(1, MAX_VERSION + 1):
        if need <= _data_codewords(v, ecl) * 8:
            ver = v
            break
    if ver is None:
        raise ValueError(f"Text too long for a QR version 1-{MAX_VERSION}: {len(data)} bytes")
    if ecl == "L" and need <= _data_codewords(ver, "M") * 8:
        ecl = "M"
    cap = _data_codewords(ver, ecl) * 8
    bits = [0, 1, 0, 0] + [(len(data) >> i) & 1 for i in range(7, -1, -1)]
    for b in data:
        bits += [(b >> i) & 1 for i in range(7, -1, -1)]
    bits += [0] * min(4, cap - len(bits))
    bits += [0] * (-len(bits) % 8)
    codewords = [int("".join(map(str, bits[i:i + 8])), 2) for i in range(0, len(bits), 8)]
    pad = 0xEC
    while len(codewords) < cap // 8:
        codewords.append(pad)
        pad ^= 0xEC ^ 0x11
    allwords = _add_ecc_and_interleave(codewords, ver, ecl)

    m = _Matrix(ver)
    _draw_function_patterns(m, ver)
    _draw_codewords(m, allwords)
    if mask is None:
        best = None
        for k in range(8):
            _apply_mask(m, k)
            _draw_format_bits(m, ecl, k)
            p = _penalty(m.mod)
            if best is None or p < best[0]:
                best = (p, k)
            _apply_mask(m, k)  # XOR again: undo
        mask = best[1]
    _apply_mask(m, mask)
    _draw_format_bits(m, ecl, mask)
    return [row[:] for row in m.mod]
