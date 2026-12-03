# Design

Why V3.11 is shaped the way it is. Short version; the long version is in the
internal documents.

## 1. One operation

Two units are the same if and only if their bytes are identical. No metric,
no threshold, no learned representation.

The question is therefore not "how accurate is recognition" but **how much
structure can grow from that one operation**.

## 2. Everything leaves a record

```text
match        → an index
failure      → a gap: an affirmative claim that the data are insufficient
negation     → the old claim moves to N, the reason stays in A
similarity   → a C group
a C group    → a W whole
```

A gap is not an error. It is a record of what was looked at and could not be
covered. It closes when those bytes are later matched.

## 3. Base variables must have a receptor

This is the rule everything else is checked against.

```text
necessity     without preprocessing, the variable cannot be obtained at all
sufficiency   preprocessing produces it directly, without inference
```

```text
frames     retina            → base
sound      cochlea           → base
force      pressure sensors  → base
angle      vestibular        → base
displacement  no receptor    → derived (visual flow)
depth         no receptor    → derived (parallax)
wind          no anemometer  → derived (from leaves, sound, pressure)
```

**Force is force.** Push, grip, lift and hit are not different forces; they
are the same force in different configurations (direction, elevation, and
what else is happening).

## 4. The direction domain

A force is three numbers: azimuth, elevation, magnitude.

```text
azimuth      left/right, -180°..180°
elevation    up/down, -90°..90°
magnitude    0..1
```

Commands use the same domain: forward is 0°. Judgments become angle
relations instead of four named directions.

## 5. Judgments compare, they do not threshold

```text
blocked     command forward + pressure + little movement
pushed      pressure + movement with no command
```

Each is a comparison between two measured quantities, not a constant. Where a
threshold was unavoidable it was replaced by a value computed from the data
(Otsu for image segmentation; single-linkage cut at the largest gap for
regions).

## 6. Problems drive behaviour

```text
P1  motion without contact and without explanation
P2  a property of a variable still undetermined
P3  a prediction that missed
P4  two modalities disagreeing about the same place
```

A problem opens with a cost and closes with a reason. Behaviour chooses what
to do next from the ledger: test an undetermined property, walk to an
unexplained place, or explore.

## 7. What approximation buys

Prediction outputs a set of candidate bytes per position.

```text
single value      80.3%   (worse than assuming nothing changes)
candidate set     95.0%   (mean set size 1.23)
```

Approximate equality is used **only** for prediction. Judgment stays exact.

## 8. What is deliberately absent

```text
no scoring of results (no counts, no confidence, no stability)
no physics inside judgment
no thresholds in judgment
no hardware
```

## 9. Known failures

Documented rather than hidden:

```text
displacement modules        the encoder transforms direction codes, it does not slide content
pairwise similarity groups  625 units produced 23,705 groups
wholes as intersections     always empty
nearest-match for stereo    mismatches neighbours; order is the correct invariant
```

## 9b. Re-affirmation

A negation is a claim with a reason. That makes "does this negation still
stand?" answerable without counting:

```text
every reason negated   → the negation falls, the record returns to A
one reason still stands→ the negation holds
reasons form a cycle   → unknown; recorded as "cycle", nothing changes
```

Recursion: a reason that is itself negated is not valid, so the chain
alternates. Two levels restore the record; three levels keep the negation.

`None` (cycle) propagates upward: the system records that it cannot decide
rather than guessing.

## 10. What this is not

Not a robot, not a product, not a claim about cognition. It is a record of
how far one operation can be pushed, and where it stops.
