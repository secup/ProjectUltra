"""A model of link's rung change (docs/design/link.md, Rung changes) under faults.

It mirrors src/link/rung_command.cpp (the receiver's RungCommander) and the sender's rule in
src/link/turns.cpp (obey a command heard; step down one rung after kUnheardTurnsToStepDown windows
in a row with no answer) in a few lines, and runs them under random misread marks and lost ACKs,
then a clean stretch, on a channel that carries rungs 1..best (a channel that carries a rung
carries every slower one). rx is assumed to try every robust data shape, so a member decodes
(with probability `pdec`) whenever the sender's rung carries, and its shape names that rung.

An ACK reaches the sender only if the receiver keyed it from the sender's true end and it is not
lost. A run is stranded when nothing decodes over the clean stretch's last 30 bursts. This is a
state model: no sample clock and no send budget, so it says nothing about timing margins.

    python -I tests/link/rung_command_model.py
"""

import random

UNHEARD_TURNS_TO_STEP_DOWN = 2


class Commander:
    """RungCommander as built: a decoded rung outranks the mark; each mark keeps a rung; recall."""

    def __init__(self, first):
        self.cur, self.mark, self.prov, self.out, self.other, self.recall = (
            first, 0, False, None, None, False)

    def want(self, rung):
        if self.out is None and not self.prov and not self.recall and rung != self.cur:
            self.out = rung

    def ack(self):
        if self.out is not None:
            return self.out
        return self.cur if self.recall else None

    def follow(self, mark, rung):
        flipped = mark != self.mark
        if flipped and self.prov and self.other == rung:
            self.out = self.cur
        elif flipped or self.out == rung:
            self.out = None
        if flipped:
            self.other = self.cur
        self.cur, self.mark, self.prov, self.recall = rung, mark, False, False

    def burst(self, mark, decoded_at):
        if decoded_at is not None:
            self.follow(mark, decoded_at)
            return self.cur
        if mark == self.mark:
            self.prov = self.recall = False
            return self.cur
        if self.prov:
            self.out = self.cur
            self.cur, self.other = self.other, self.cur
            self.mark, self.prov = mark, False
            return self.cur
        if self.out is None:
            if self.other is None:
                return None
            self.recall = True
            return self.other
        named, self.other = self.out, self.cur
        if named > self.cur:
            self.out = self.cur
        else:
            self.out, self.prov = None, True
        self.cur, self.mark = named, mark
        return named


class NoRecall(Commander):
    """#137's first rework (0640ffa6): a flipped mark with no command answered, never recalled."""

    def want(self, rung):
        if self.out is None and not self.prov and rung != self.cur:
            self.out = rung

    def ack(self):
        return self.out


def run(seed, design, best, misread, start, step_down, lost=0.3, pdec=0.5, faulty=40, clean=120):
    """Returns (bursts since the last decode, decoded share of the clean stretch)."""
    rnd = random.Random(seed)
    receiver, rung, mark, unheard = design(start), start, 0, 0
    decoded_clean, last_decode = 0, faulty - 1
    for t in range(faulty + clean):
        faults = t < faulty
        observed = mark ^ (1 if faults and rnd.random() < misread else 0)
        decoded = rung if rung <= best and rnd.random() < pdec else None
        named = receiver.burst(observed, decoded)
        if not faults and decoded is not None:
            decoded_clean, last_decode = decoded_clean + 1, t
        # rate: down a rung on a failed burst, now and then up one on a decoded one
        if decoded is None:
            receiver.want(max(1, receiver.cur - 1))
        elif rnd.random() < 0.3:
            receiver.want(min(3, receiver.cur + 1))
        command = receiver.ack()
        heard = named == rung and not (faults and rnd.random() < lost)
        unheard = 0 if heard else unheard + 1
        if heard and command is not None and command != rung:
            rung, mark, unheard = command, mark ^ 1, 0
        elif step_down and unheard >= UNHEARD_TURNS_TO_STEP_DOWN and rung > 1:
            rung, mark, unheard = rung - 1, mark ^ 1, 0
    return faulty + clean - 1 - last_decode, decoded_clean / clean


def main():
    for step_down in (False, True):
        for design in (Commander, NoRecall):
            for misread in (0.01, 0.3):
                results = [run(seed, design, best, misread, start, step_down)
                           for seed in range(700) for best in (1, 2, 3) for start in (1, 2, 3)]
                stranded = sum(gap >= 30 for gap, _ in results)
                share = sum(s for _, s in results) / len(results)
                print(f"step-down {str(step_down):5s} {design.__name__:9s} misread {misread:4}: "
                      f"stranded {stranded:4d}/{len(results)}, decoded share {share:.3f}")


if __name__ == "__main__":
    main()
