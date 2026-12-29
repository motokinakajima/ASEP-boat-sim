"""When is a run over? When the swarm has settled: for 10 minutes, the middle of the three boats stayed in one place.

Only the true positions are used, so the rule is the same for every method. It says nothing about where the swarm settled;
whether that is the bottom of a valley is a separate question.

The GPS wanders and pushes the whole swarm around by a few metres, so the middle is averaged over 30 s first. Staying within
CIRCLE_M is not enough: a swarm that creeps down a flat slope does that too. So the first and the last 5 minutes must also agree."""
import math

BLOCK_S = 30
BLOCKS = 20         # 10 minutes
CIRCLE_M = 5.0
CREEP_M = 1.5


def is_settled(blocks):
    """blocks: the middle of the swarm, averaged over 30 s each, the newest last."""
    if len(blocks) < BLOCKS:
        return False
    last = blocks[-BLOCKS:]
    mean = lambda points: tuple(sum(p[i] for p in points) / len(points) for i in (0, 1))
    return (max(math.dist(p, mean(last)) for p in last) < CIRCLE_M
            and math.dist(mean(last[:BLOCKS // 2]), mean(last[BLOCKS // 2:])) < CREEP_M)


class Watch:
    """Follows the recordings of a run while they are being written."""

    def __init__(self, paths, from_s):
        self.paths, self.from_s = list(paths), from_s
        self.read = [0] * len(self.paths)       # how far each file has been read
        self.sums = [{} for _ in self.paths]    # block number: [how many, sum of x, sum of y]
        self.t = [0.0] * len(self.paths)
        self.blocks, self.settled_at_s = [], None

    def look(self):
        """Seconds of autonomy after which the swarm counted as settled, or None."""
        for i, path in enumerate(self.paths):
            with open(path, "rb") as file:
                file.seek(self.read[i])
                new = file.read()
            new = new[:new.rfind(b"\n") + 1]        # the last line may be half written
            self.read[i] += len(new)
            for line in new.decode().splitlines():
                if line.startswith("t,"):
                    continue
                t, x, y = map(float, line.split(",", 3)[:3])
                self.t[i] = t
                if t >= self.from_s:
                    s = self.sums[i].setdefault(int((t - self.from_s) // BLOCK_S), [0, 0.0, 0.0])
                    s[0], s[1], s[2] = s[0] + 1, s[1] + x, s[2] + y
        while self.settled_at_s is None and min(self.t) >= self.from_s + (len(self.blocks) + 1) * BLOCK_S:
            each = [s.pop(len(self.blocks), None) for s in self.sums]
            if None in each:
                raise RuntimeError("a recording has a gap of 30 s")
            self.blocks.append(tuple(sum(e[k] / e[0] for e in each) / len(each) for k in (1, 2)))
            if is_settled(self.blocks):
                self.settled_at_s = len(self.blocks) * BLOCK_S
        return self.settled_at_s
