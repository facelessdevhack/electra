"""Exact integer reference for the divider histogram regression using Tyche's SplitMix64 counter stream."""

MASK = 2**64 - 1
SCALE = 2**53
TAG = int.from_bytes(b"eldivtol", "little")
INDEX_STEP = 0x9E3779B97F4A7C15
DRAW_STEP = 0xD1B54A32D192ED03


def word(seed, index, draw):
    key = (seed + TAG + index * INDEX_STEP + draw * DRAW_STEP) & MASK
    z = ((key ^ (key >> 30)) * 0xBF58476D1CE4E5B9) & MASK
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK
    return (z ^ (z >> 31)) >> 11


if __name__ == "__main__":
    bins = [0] * 6
    for index in range(16384):
        upper = 950 * SCALE + 100 * word(2026, index, 0)
        lower = 1900 * SCALE + 200 * word(2026, index, 1)
        # Compare exact tap voltage to each threshold in tenths of a volt.
        slot = sum(90 * lower >= t * (upper + lower) for t in range(58, 63))
        bins[slot] += 1
    print(bins)
