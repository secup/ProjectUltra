"""A state model of link's rung change (docs/design/link.md, Rung changes) under faults.

It mirrors src/link/rung_command.cpp (the receiver's RungCommander) and the sender's rule in
src/link/turns.cpp (obey a command heard; step down one rung after kUnheardTurnsToStepDown
windows in a row with no usable answer, or with one commanding its own rung) in a few lines,
at the robust rungs: from an OFDM rung the sender's walk crosses to rung 3 (test_walk_down.cpp).

Each run draws its per-turn variates first, so every design meets the same channel and faults:
- the channel carries rungs 1..best (a channel that carries a rung carries every slower one),
  best moving at random (4 % a turn), worse and better;
- for the first 40 turns: chirps missed (10 %: no reading, no ACK), marks misread, ACKs lost;
- a member decodes with probability 0.6 when the sender's rung carries (rx tries every robust
  shape, so its shape names that rung);
- rate wishes one rung down on a failed burst, now and then one up on a decoded one.

An ACK reaches the sender when it is not lost and starts inside the sender's window: keyed from
the sender's true end, or (with `overlap`) from the other of rungs 2 and 3, whose windows overlap
(an end 6,144 samples off plus allowed lateness). The score is the longest run of
bursts with nothing decoded after the faults stop (30 or more: stalled), and the decoded share.
No sample clock, send budget or link-lost timer: a state check, not a timing one.

    python -I tests/link/rung_command_model.py
"""

import random

UNHEARD_TURNS_TO_STEP_DOWN = 2


class Commander:
    """RungCommander as built: a decoded rung outranks the mark; a flipped mark with no command
    adopts the rung left provisionally, as an uncarried down step does."""

    def __init__(self, first):
        self.cur, self.mark, self.prov, self.restore, self.out, self.other = (
            first, 0, False, None, None, None)

    def want(self, rung):
        if self.out is None and not self.prov and rung != self.cur:
            self.out = rung

    def ack(self):
        return self.out

    def adopt(self, mark, rung, restore):
        self.other, self.cur, self.mark, self.prov, self.restore = (
            self.cur, rung, mark, True, restore)

    def follow(self, mark, rung):
        flipped = mark != self.mark
        if flipped and self.prov and self.other == rung:
            self.out = self.restore
        elif flipped or rung != self.cur or self.out == rung:
            self.out = None
        if flipped:
            self.other = self.cur
        self.cur, self.mark, self.prov = rung, mark, False

    def burst(self, mark, decoded_at):
        if decoded_at is not None:
            self.follow(mark, decoded_at)
            return self.cur
        if mark == self.mark:
            self.prov = False
            return self.cur
        if self.prov:
            self.out = self.restore
            self.cur, self.other = self.other, self.cur
            self.mark, self.prov = mark, False
            return self.cur
        if self.out is None:
            if self.other is None:
                return None
            self.adopt(mark, self.other, None)
            return self.cur
        named = self.out
        if named > self.cur:
            self.out, self.other, self.cur, self.mark = self.cur, self.cur, named, mark
        else:
            self.out = None
            self.adopt(mark, named, named)
        return named


class Recall(Commander):
    """#137 at b0228a96: a flipped mark with no command answered at the rung left, the current
    rung commanded back (a recall); a usable word always reset the sender's count."""

    def __init__(self, first):
        super().__init__(first)
        self.recall = False

    def want(self, rung):
        if self.out is None and not self.prov and not self.recall and rung != self.cur:
            self.out = rung

    def ack(self):
        if self.out is not None:
            return self.out
        return self.cur if self.recall else None

    def follow(self, mark, rung):
        super().follow(mark, rung)
        self.recall = False

    def burst(self, mark, decoded_at):
        if decoded_at is None and mark != self.mark and not self.prov and self.out is None:
            if self.other is None:
                return None
            self.recall = True
            return self.other
        if decoded_at is None and mark == self.mark:
            self.recall = False
        return super().burst(mark, decoded_at)


def variates(seed, turns):
    rnd = random.Random(seed)
    best, drawn = rnd.choice((1, 2, 3)), []
    for _ in range(turns):
        if rnd.random() < 0.04:
            best = rnd.choice((1, 2, 3))
        drawn.append(dict(best=best, misread=rnd.random(), lost=rnd.random(),
                          decode=rnd.random(), up=rnd.random(), chirp=rnd.random()))
    return drawn


def run(drawn, design, start, misread, stale_counts, overlap, lost=0.3, pdec=0.6,
        missed_chirp=0.1, faulty=40):
    receiver, rung, mark, unheard = design(start), start, 0, 0
    gaps, gap, decoded_count = [], 0, 0
    for t, x in enumerate(drawn):
        faults = t < faulty
        if faults and x['chirp'] < missed_chirp:
            named, decoded = None, None  # the chirp missed: no reading, no ACK
        else:
            observed = mark ^ (1 if faults and x['misread'] < misread else 0)
            decoded = rung if rung <= x['best'] and x['decode'] < pdec else None
            named = receiver.burst(observed, decoded)
            if decoded is None:
                receiver.want(max(1, receiver.cur - 1))
            elif x['up'] < 0.3:
                receiver.want(min(3, receiver.cur + 1))
        if not faults:
            if decoded is not None:
                decoded_count, gap = decoded_count + 1, 0
            else:
                gap += 1
            gaps.append(gap)
        command = receiver.ack() if named is not None else None
        in_window = named == rung or (overlap and {named, rung} == {2, 3})
        heard = named is not None and in_window and not (faults and x['lost'] < lost)
        if heard and command is not None and command != rung:
            rung, mark, unheard = command, mark ^ 1, 0
            continue
        stale = heard and command == rung and stale_counts
        unheard = 0 if heard and not stale else unheard + 1
        if unheard >= UNHEARD_TURNS_TO_STEP_DOWN and rung > 1:
            rung, mark, unheard = rung - 1, mark ^ 1, 0
    return max(gaps), decoded_count / (len(drawn) - faulty)


def main():
    designs = (("built", Commander, True), ("no stale rule", Commander, False),
               ("b0228a96", Recall, False))
    for overlap in (False, True):
        for name, design, stale in designs:
            for misread in (0.01, 0.3):
                results = [run(variates(seed, 200), design, start, misread, stale, overlap)
                           for seed in range(1500) for start in (1, 2, 3)]
                stalled = sum(g >= 30 for g, _ in results)
                share = sum(s for _, s in results) / len(results)
                print(f"overlap {int(overlap)} {name:13s} misread {misread:4}: "
                      f"stalled {stalled:3d}/{len(results)}, decoded share {share:.3f}")


if __name__ == "__main__":
    main()
