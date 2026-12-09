# cover_cup_lid
## Task
- Set the lid centred and level on the cup. The cup tips over at a touch: touch only the lid.
- The instruction asks only for the lid on the cup: leave the cup standing, never grasp or lift it.
- The lid: a flat, very light disc. measure gave its centre; its width read short (probe L0-L15).
## Flow
1. measure('cup lid', cams=['head']) and measure('cup', cams=['head']) (probe L0-L15; 37/37).
2. Raise both 15 cm as they start; then, in the next cell, hand(arm, 'point', fingers={'middle': 0})
   for each (probe L15; lifted 9/10). Shaping first gripped a nearby cup (V1, V6 r3; 4/4).
3. Hands empty and high, turn the waist to face midway between the lid and the cup (heading seen
   from a point a little in front of the robot's origin); a lid far to one side: face the lid (probe
   L0; 3/3; V11 r3). Measure the cup right after the turn (probe L0-L15; 17/17); measure it again
   before the carry (Flow 7).
4. The lid's width D: its extent across the head's line of sight, the distance between to_world on
   the two pixels just inside its outline where it is widest across that line, in the head picture
   (measure's size reads it short). Each hand above its side of the lid: pitch=90, the left yaw +14
   and the right -14 (positive turns counter-clockwise seen from above; at these the pads face the
   lid: hand geometry; turned the other way, the two-hand moves after the squeeze were refused),
   path='swing', 23 cm above the table (if refused: 19, then 16 cm); index tip D/4 farther than the
   lid's centre (the squeeze line halfway from the centre to the rim) and D/2 + 3 cm to its side, 3
   cm clear of the rim (probe L0-L15; 39/41 reached; D from the outline: untested as written).
5. Each hand straight down with contact=True to 0.5 cm below the table top (the lid's on_z), then
   each in with contact=True to D/2 - 0.4 cm from the lid's centre, 9-14 mm past first touch (the
   fingers' own give: Verified parameters) (probe L0-L15; 37/37 lifted; aimed from D: untested as
   written).
6. goto('both', by=(0, 0, 0.03)); the wrist pictures show the lid level between both index tips,
   else set it down, release (11) and squeeze again (V6, V11 r3). Its centre: the tips' midpoint
   moved toward the robot by Flow 4's D/4, the squeeze line's offset (probe L0-L15; within 2 mm); a
   wrist reading was 6 mm off (V11 r3).
7. Measure the cup again now, from a picture that shows it (head, else a wrist picture; a point on
   it); a reading at the held lid is the lid (V1 r3); hidden in all: raise both 5 cm, look again
   (untested as written). Dry-run, then lift until the index tips are 2.5 cm above its rim; dry-run,
   then one goto('both', by=...) putting that centre over it (probe L5-L15; 12/12).
8. One goto('both', by=(0, 0, -d), contact=True) to the index tips 0.5 cm above the rim; keep
   holding (probe L0-L15; 20/20; from 4 cm above it 4/4). Hand by hand tilted the lid on the rim
   (probe L15; 1/1; L15 r3). If the task goes on: release (11), raise both (untested).
9. Two legs if lid and cup are far apart sideways or a dry run refused. Lid far out: carry it part
   way toward the cup, a little nearer the robot; one goto('both', contact=True) down to the table;
   release (11); raise each hand 15 cm (8 if refused); face midway between that lid centre (6) and
   the cup; 4-8 there (probe L0; 5/5).
10. Cup far out: set the lid down halfway, a little nearer, well clear of the cup; raise both 15 cm;
    face the cup; squeeze along the torso's lines, yaws the waist's yaw +14 (left) and -14 (right),
    as in step 4 (probe L5, L10; 3/3).
11. Release: six times left then right 1.5 mm out, contact=True; then both 1.5 cm out (probe L0-L15;
    12/12).
## Verified parameters
- Squeezes 9-14 mm past first touch held 37/37, 5 mm did not (probe L5): the fingers give that much
  before they hold (hand); carries stayed level.
## Common failures and fixes
- A waist turn while holding tilted the lid 10-21 degrees: turn with empty hands (probe L5, V16 sk).
- With the hands 8 cm up, turns and home() swept a hand over the cup (probe L0; 4/4): raise them 15
  cm.
- measure missed the cup behind the arms (probe L0-L15; 16/18 before the carry) or read the lid as
  the cup (V1 r3): measure it from a picture that shows it (Flow 7). No lid found:
  measure(('head', (x, y))).
- Approach refused: the outer hand's yaw 10 degrees nearer 0 reached (V11 r3 t13); else the heading
  5 degrees at a time (L10: +3/+4). A swing descent hit the lid, other yaws held it tilted (V11 r3).
- Cup caught in a hand: lower the whole raise, then flat (stood V6 r3 2/2; 1 cm short fell V1 r3).
- One fingertip per hand, flat palms, pinches or wraps never held it (probe L15, V6 sk, r2; 0/29).
## Final checks
- Before lowering: lid level, its centre over the cup's reading, the cup standing (probe L0-L15).
