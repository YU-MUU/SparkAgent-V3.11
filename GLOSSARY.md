# Glossary

Every term used in the code and the documents, with the name in the code.

## Storage

| Term | Code | Meaning |
|---|---|---|
| Ard | `Ard` | the single store; all raw data live here |
| record | `Raw` | zone + internal time + bytes + name |
| zone | `ZONES` | S F M P H T D R |
| internal time | `t` | logical tick, 1/30 s |
| index | `Index` | the only product of a match; data never moves |
| A index | `"A"` | affirmed |
| N index | `"N"` | comparison failed / negated side |
| X index | `"X"` | co-occurrence across zones at the same time |
| M index | `"M"` | a record was produced by an action |
| D index | `"D"` | the angles at which a unit was seen |

## Judgment

| Term | Code | Meaning |
|---|---|---|
| exact match | `judge_part` | same zone, byte-for-byte equality |
| unit | `unit` | fixed-length comparable bytes (12) |
| encoder | `encode_frame` | pixels → units |
| gap | `gap`, `Q_` prefix | failed comparison recorded as an affirmative claim |
| negation | `negate` | old claim moves to N; the reason stays in A |
| label | `label` | short name from a recursive compression of grounds |
| record zone | `R` | the system's own judgments, indexed once |

## Growth

| Term | Code | Meaning |
|---|---|---|
| similarity | Jaccard over unit sets | used only for grouping |
| C group | `C_` prefix | a record with its most similar partners |
| W whole | `W_` prefix | a C group with ≥2 members, taken as one thing |
| variable | `V_` prefix | a region + properties inferred from evidence |
| problem | `note_problem` | P1 unexplained motion, P2 undetermined property, P3 prediction miss, P4 modal conflict |
| sporadic | `close_sporadic` | closed after a window with no recurrence |
| negation stands | `standing_negation` | true / false / unknown (cycle) |
| re-affirm | `reaffirm` | a negated record returns to A when its reasons fall |
| cycle | `cycle` record | reasons defeat each other; left undecided |

## Direction and motion

| Term | Code | Meaning |
|---|---|---|
| azimuth | `az` | left/right angle, degrees |
| elevation | `el` | up/down angle, degrees |
| force | `Sensors.touch` | pressure per body direction |
| command | `M` zone | what the body asked for |
| ego-motion | `ego_robust` | self-displacement estimated from the visual flow |

## Methods

| Term | Code | Meaning |
|---|---|---|
| method library | `Avc_` / `Org_` | verified methods / initial action library |
| problem ledger | `open_problems` | open problems, with reasons for closing |
| base variable | `BASE_VARIABLES` | must have a receptor |

## World

| Term | Code | Meaning |
|---|---|---|
| body | `Agent` | position, radius, height, arm |
| mover | `Mover` | an obstacle that moves and shoves |
| leaf | `Leaf` | light object moved by wind and touch |
| gust | `GUST_X`, `GUST_Z` | a local intermittent wind region |
| buzzer | `buzzers` | makes sound, moves nothing |
