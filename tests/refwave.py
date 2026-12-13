"""Independent reference waveforms and decoders (plain Python, no engine code).
Used so the engine is not only checked against itself."""


def uart_encode(data, L, idle=20, stop_bits=1, frac=1.0, gap=0, corrupt=None):
    """Levels per cycle. L = cycles per bit; frac scales bit length (baud error).
    corrupt: optional fn(frame_index, bit_index, value) -> value."""
    out = [1] * idle
    for fi, b in enumerate(data):
        bits = [0] + [(b >> i) & 1 for i in range(8)] + [1] * stop_bits
        if corrupt:
            bits = [corrupt(fi, k, v) for k, v in enumerate(bits)]
        s = len(out)
        for k, v in enumerate(bits):
            n = s + int(round((k + 1) * L * frac)) - len(out)
            out.extend([v] * n)
        out.extend([1] * gap)
    out.extend([1] * (12 * L))
    return out


def uart_decode(levels, L):
    """Mid-bit sampling UART decoder. Returns (bytes, framing_errors)."""
    data, ferr, t = [], 0, 1
    n = len(levels)
    while t < n:
        if levels[t - 1] == 1 and levels[t] == 0:
            mid = t + L // 2
            if mid + 9 * L >= n:
                break
            if levels[mid] != 0:
                t += 1
                continue
            b = 0
            for i in range(8):
                b |= levels[mid + (i + 1) * L] << i
            if levels[mid + 9 * L] != 1:
                ferr += 1
            data.append(b)
            t = mid + 9 * L
        else:
            t += 1
    return data, ferr


def spi_decode(cs, sck, mosi, miso):
    """Mode 0: sample on SCK rising edges while CS low, MSB first, per CS frame."""
    frames, cur_o, cur_i, nb = [], 0, 0, 0
    for t in range(1, len(cs)):
        if cs[t - 1] == 1 and cs[t] == 0:
            cur_o = cur_i = nb = 0
        if cs[t] == 0 and sck[t - 1] == 0 and sck[t] == 1:
            cur_o = (cur_o << 1) | mosi[t]
            cur_i = (cur_i << 1) | miso[t]
            nb += 1
        if cs[t - 1] == 0 and cs[t] == 1:
            frames.append((cur_o, cur_i, nb))
    return frames


def spi_controller_script(data, half, idle=20):
    """Reference SPI mode-0 controller: returns dict of per-cycle levels."""
    cs, sck, mosi = [1] * idle, [0] * idle, [0] * idle
    for b in data:
        for i in range(8):
            v = (b >> (7 - i)) & 1
            cs += [0] * half
            sck += [0] * half
            mosi += [v] * half
            cs += [0] * half
            sck += [1] * half
            mosi += [v] * half
        cs += [0] * half + [1] * (4 * half)
        sck += [0] * (5 * half)
        mosi += [0] * (5 * half)
    return {"cs": cs, "sck": sck, "mosi": mosi}


def i2c_decode(scl, sda):
    """Returns list of transactions: each is list of (byte, ack_bit), plus
    flags for start/stop seen."""
    txs, cur, bits, inside = [], None, [], False
    for t in range(1, len(scl)):
        if scl[t] == 1 and scl[t - 1] == 1:
            if sda[t - 1] == 1 and sda[t] == 0:      # START
                cur, bits, inside = [], [], True
                continue
            if sda[t - 1] == 0 and sda[t] == 1 and inside:  # STOP
                txs.append(cur)
                inside = False
                continue
        if inside and scl[t - 1] == 0 and scl[t] == 1:
            bits.append(sda[t])
            if len(bits) == 9:
                b = 0
                for x in bits[:8]:
                    b = (b << 1) | x
                cur.append((b, bits[8]))
                bits = []
    return txs
