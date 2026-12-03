# V3.11

Recognition starts from one operation: two units are the same if and only if
their bytes are identical. Everything else — indexes, gaps, negation,
similarity groups, wholes, prediction, variables, limbs — is built on top of
it, and every layer keeps a record of the comparison that produced it.

Repository: <https://github.com/YU-MUU/SparkAgent-V3.11>

**Software** [![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24771498.svg)](https://doi.org/10.5281/zenodo.24771498)  
**Paper** [![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.24771517.svg)](https://doi.org/10.5281/zenodo.24771517)

> **Status: research prototype.** No hardware. All sensors are simulated.
> Nothing here is a product.

![demo](poster_v311.png)

Left: what the body sees. Right: the same moment from a spectator camera.

## What is in here

```text
Body/v3b.py        the core: zones, exact matching, indexes, gaps, negation,
                   labels, rewards, similarity groups, wholes, prediction,
                   variables, problem ledger, direction records
Body/field.py      the encoder: pixels → fixed-length units; approximate equality
world_v2.py        a small 3D world: collision, contact, wind, leaves, movers,
                   a body with arms and legs
vision.py          Otsu threshold (data-derived, not a constant)
demo_v311.py        first-person + third-person demo
run_*.py           the experiments behind RESULTS.md
test_actions*.py   test actions that use only senses (no world coordinates)
tests/             unit tests for the core
```

## Paper

*Recognition from Exact Comparison, with Reversible Negation* —
<https://doi.org/10.5281/zenodo.24771517> (version: <https://doi.org/10.5281/zenodo.24771518>).

## Quick start

```bash
pip install -r requirements.txt
python -m unittest discover -s tests     # core tests
python demo_v311.py                       # 20 s, writes demo_v311.mp4
python run_spherical2.py                 # force direction in a spherical domain
python run_limbs.py                      # jumping and reaching
```

## What changed in 3.11

Negation can now be undone, without counting:

```text
a negation is a claim with a reason
if every reason for it has itself been negated  → it is re-affirmed
if the reasons form a cycle                     → recorded as "cycle", left as is
```

A record can now say: *I thought it was wrong, and then I found I was wrong about that.*

## The one idea

```text
compare bytes → add an index
fail          → record a gap ("data insufficient here")
no sensor     → derive it, never invent it
```

**Base variables must have a receptor.** Force comes from pressure sensors;
displacement has no receptor, so it is derived from the visual flow.

## What the measurements say

```text
exact matching on video     66.2% of units (4 clips)
noise ±2 grey levels        76% → 23%
prediction (candidate sets) 95.0% hit, mean set size 1.23
parallax at 160×120         8.5 / 5.5 / 4.0 px for 4 / 6 / 9 m
force direction             azimuth and elevation, validated on known positions
limbs                       jump clears a 0.65 m obstacle; arm at 60° reaches 1.68 m
```

## What is not here

```text
no hardware: no camera, microphone, or real sensor
no learned encoder
no comparison against other architectures
no claim that any of this is cognition
```

## Reading order

1. `DESIGN.md` — why it is built this way
2. `GLOSSARY.md` — every term, with the code name
3. `Body/v3b.py` — the core
4. `RESULTS.md` — the numbers, including the failures

## License

AGPL-3.0-or-later. See `LICENSE`.
