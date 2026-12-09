# take_the_book
## Task
- The instruction: the named arm tilts and takes out a book from the middle of the bookshelf.
  Keep every other book on the board.
## Flow
1. Measure with to_world on head pixels along one row at the spines' mid-height: fronts, tops, the
   board and its edge (probe L0-L15). Touching spines read as one: split them where the tops step;
   the splits varied run to run (probe L0, L5 r13; nothing left to choose: L0 r13, 2/26).
2. Choose a book on the named hand's side near the robot's middle (dry runs reach it), no taller
   neighbour toward the middle; of those the spine standing furthest forward, then the shorter
   (probe L5 r13, 6/6; a tall book did not turn: probe L0).
3. Named hand 'point', the other 'wrap' at 0. First the named hand, pitch 30, yaw, roll 0: swing to
   a clear point off the chosen book, from step 1's readings: its index tip (the point's grasp
   point) 21 cm in front of the spine's front, 17 cm to the named side of its middle, 7 cm over its
   top (probe L0, L5 r13: 19/19; after the fist, it stopped 34 cm short where the fist had crossed:
   probe L5 r13, 2/2).
4. The fist, pitch, yaw, roll 0: swing to a clear point 27 cm in front of the measured fronts, 10 cm
   over the measured board, out on its side; line to 3 cm from the book's middle on its named side
   (stops short: go on); down to the board; line in to 15 cm before the spine's front (the book's
   measured height, top - board, less the fist's reach ahead of its grasp point, about 6 cm: the
   lying book's top then rests over the fist's front; farther out, it slid off), aimed 3.5 cm under
   the board (the fist's grasp point sits that far from what it presses: Verified parameters) (probe
   L0, L5 r13: 23/23).
5. Point: line to 4.4 cm behind the spine, 4.5 cm over it; contact down to 1.5 cm under its top.
   Tilt: contact lines along the path of that top point as the book turns about its bottom front
   edge (radius: its measured height, top - board) to 20, 40 and 55 degrees from upright, each aimed
   2, 3 and 3 cm below the path (a press: it stops on the book) (probe L0-L15: 31/35; probe L0, L5
   r13: 19/22).
6. At once release: goto(by=(-0.06, 0, 0.10)), then 12 cm to its own side, by lines (probe L0, L5
   r13: 18/21). From the head measure the lying book: front end, top, faces at three points.
7. Up 8 cm by line, then hand(arm, 'flat', fingers={'thumb': [91.3, 26.5, -18.8, 9.6]}, the other
   four 0) (probe L0, L5 r13: 3/3; done 8 cm lower it threw the book off once: L5 r13).
8. Palm middle (the flat grasp point), pitch 60, yaw, roll 0 (90 never reached, 75 once: probe L0,
   L5 r13): on the middle line of the lying book's two measured faces at the palm's x, moved 0.6 cm
   to the thumb's side (the hand's own offset: palm middle to the thumb-finger gap); at most 7 cm in
   from its measured front end, and the index tip (11 cm ahead at pitch 60: hand) 0.8 cm short of
   the measured row front.
9. One line to 11 cm over the top (the straight fingers hang 9 cm under the palm: hand; if it ends
   short, the same line again), then contact down to 2.5 cm over it (probe L0 r13: 1/1 held).
10. Close: fingers={'thumb': [91.3, 45.3, -11.7, 9.6]}, then each finger [20, 0, 0, 0]: all five
    touching (probe L0 r13: 3/3). Lift 3 cm by line; the fist 8 cm down, then 8 cm back and aside.
11. Pull 10 cm toward the robot and 3 cm up by line: the book came along 9.6 and 9.8 cm (probe L0
    r13: 2/3; once the line did not run). Dry run first; if it fails, legs of 5 or 3 cm (untested).
## Verified parameters
- A pressing fist stopped with its grasp point 3.3-3.6 cm over what it pressed (probe L0-L15).
## Common failures and fixes
- A pinch pointing down at the lying book closed empty (V6 t13, t21-t22, t36-t39 r13); presses and
  drags after it moved the book back into the row, then off the board (V6 t13-t44 r13; V11, V16,
  L5 r3): the first grasp decides; use steps 7-10 once, carefully.
- With the palm 8 cm over the lying book the fingers struck it: stopped 2-16 cm short, pushed it
  3-8 cm (probe L0, L5 r13: 4/6); a swing there threw it off (probe L5 r13): step 9.
- The aside line of step 6 stopped 3-5 cm short and a book fell, each time (probe L0, L5 r13: 3/21):
  first rise to 8 cm over the tallest top of step 1 (untested).
## Final checks
- The head picture shows the book above the board in the named hand; the fist away (untested).
