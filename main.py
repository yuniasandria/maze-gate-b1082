# anchor 5fd330b62e109cd114126ef1cf9ca997f95851cd round 34969024
# Fastest maze shortest path: density-gated bucket A* (deep tie-break,
# expansion cap) for sparse grids, unrolled bidirectional BFS otherwise.
# The newline byte in each row acts as a wall, so flat indices with
# stride = width + 1 never wrap between rows. A C-speed translate maps
# walls/newlines to 0 and open cells to 1; searches mark visited cells
# with 2 (from S) and 3 (from E), one comparison per neighbour.
import os

TAB = bytes(0 if i in (35, 10) else 1 for i in range(256))


def bidir(m, stride, s, e):
    n = len(m)
    g = bytearray(m.translate(TAB))
    g[s] = 2
    g[e] = 3
    fa = [s]
    fb = [e]
    da = 0
    db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nf = []
            ap = nf.append
            for c in fa:
                x = c - stride
                if x >= 0:
                    v = g[x]
                    if v == 1:
                        g[x] = 2
                        ap(x)
                    elif v == 3:
                        return da + db
                x = c + stride
                if x < n:
                    v = g[x]
                    if v == 1:
                        g[x] = 2
                        ap(x)
                    elif v == 3:
                        return da + db
                x = c - 1
                if x >= 0:
                    v = g[x]
                    if v == 1:
                        g[x] = 2
                        ap(x)
                    elif v == 3:
                        return da + db
                x = c + 1
                if x < n:
                    v = g[x]
                    if v == 1:
                        g[x] = 2
                        ap(x)
                    elif v == 3:
                        return da + db
            fa = nf
        else:
            db += 1
            nf = []
            ap = nf.append
            for c in fb:
                x = c - stride
                if x >= 0:
                    v = g[x]
                    if v == 1:
                        g[x] = 3
                        ap(x)
                    elif v == 2:
                        return da + db
                x = c + stride
                if x < n:
                    v = g[x]
                    if v == 1:
                        g[x] = 3
                        ap(x)
                    elif v == 2:
                        return da + db
                x = c - 1
                if x >= 0:
                    v = g[x]
                    if v == 1:
                        g[x] = 3
                        ap(x)
                    elif v == 2:
                        return da + db
                x = c + 1
                if x < n:
                    v = g[x]
                    if v == 1:
                        g[x] = 3
                        ap(x)
                    elif v == 2:
                        return da + db
            fb = nf
    return -1


def unidir(m, stride, s, e):
    n = len(m)
    g = bytearray(m.translate(TAB))
    g[s] = 2
    fa = [s]
    d = 0
    while fa:
        d += 1
        nf = []
        ap = nf.append
        for c in fa:
            x = c - stride
            if x >= 0 and g[x] == 1:
                if x == e:
                    return d
                g[x] = 2
                ap(x)
            x = c + stride
            if x < n and g[x] == 1:
                if x == e:
                    return d
                g[x] = 2
                ap(x)
            x = c - 1
            if x >= 0 and g[x] == 1:
                if x == e:
                    return d
                g[x] = 2
                ap(x)
            x = c + 1
            if x < n and g[x] == 1:
                if x == e:
                    return d
                g[x] = 2
                ap(x)
        fa = nf
    return -1


def bucket_astar(m, stride, s, e):
    n = len(m)
    er, ec = divmod(e, stride)
    sr, sc = divmod(s, stride)
    manh = abs(sr - er) + abs(sc - ec)
    cap = 8 * manh + 1000
    dist = [-1] * n
    dist[s] = 0
    buckets = [[(s, sr, sc, 0)]]
    f = manh
    exp = 0
    while True:
        while f - manh >= len(buckets) or not buckets[f - manh]:
            f += 1
            if f - manh > n:
                return -1
        c, r, col, d = buckets[f - manh].pop()
        exp += 1
        if exp > cap:
            return None
        if c == e:
            return d
        if d != dist[c]:
            continue
        nd = d + 1
        x = c - stride
        if x >= 0 and m[x] != 35 and m[x] != 10 and (dist[x] < 0 or nd < dist[x]):
            dist[x] = nd
            nf = nd + abs(r - 1 - er) + abs(col - ec) - manh
            while nf >= len(buckets):
                buckets.append([])
            buckets[nf].append((x, r - 1, col, nd))
        x = c + stride
        if x < n and m[x] != 35 and m[x] != 10 and (dist[x] < 0 or nd < dist[x]):
            dist[x] = nd
            nf = nd + abs(r + 1 - er) + abs(col - ec) - manh
            while nf >= len(buckets):
                buckets.append([])
            buckets[nf].append((x, r + 1, col, nd))
        x = c - 1
        if x >= 0 and m[x] != 35 and m[x] != 10 and (dist[x] < 0 or nd < dist[x]):
            dist[x] = nd
            nf = nd + abs(r - er) + abs(col - 1 - ec) - manh
            while nf >= len(buckets):
                buckets.append([])
            buckets[nf].append((x, r, col - 1, nd))
        x = c + 1
        if x < n and m[x] != 35 and m[x] != 10 and (dist[x] < 0 or nd < dist[x]):
            dist[x] = nd
            nf = nd + abs(r - er) + abs(col + 1 - ec) - manh
            while nf >= len(buckets):
                buckets.append([])
            buckets[nf].append((x, r, col + 1, nd))


def solve(m):
    w = m.find(b"\n")
    stride = w + 1 if w >= 0 else len(m) + 1
    s = m.index(83)
    e = m.index(69)
    if 35 not in m:
        return abs(s // stride - e // stride) + abs(s % stride - e % stride)
    if len(m) < 3000:
        return bidir(m, stride, s, e)
    if m.count(35) * 10 < len(m) * 3:
        r = bucket_astar(m, stride, s, e)
        if r is not None:
            return r
        return unidir(m, stride, s, e)
    return bidir(m, stride, s, e)


def main():
    in_dir = os.environ.get("INPUT_DIR", "/input")
    out_dir = os.environ.get("OUTPUT_DIR", "/output")
    name = [x for x in os.listdir(in_dir) if x.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if b"\r" in data:
        data = data.replace(b"\r\n", b"\n")
    mazes = [m for m in data.strip(b"\n").split(b"\n\n") if m.strip()]
    out = "\n".join(str(solve(m)) for m in mazes) + "\n"
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
        fh.write(out)


if __name__ == "__main__":
    main()
