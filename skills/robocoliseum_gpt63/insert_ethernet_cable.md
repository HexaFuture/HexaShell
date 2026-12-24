# insert_ethernet_cable
## Task
- Use the hand named in the instruction to insert the Ethernet plug into the network port.
## Flow
1. The plug moved on its own, 4-26 cm and up to 56° in its first 0.5-2 min, between motions too (L0,
   V1, V6 r5). Measure it from the head, then again in the next cell without robot.wait; pick once
   both agree, else measure again (L5 r6).
2. Keep its front from the look before: it turned less than 60°, and its cable can curl up beside
   the front end (probe L0, L5 r5).
3. `find(cam, 'white plug')` outlines it with part of its cable (V1 r5 t7; probe L0, L5 r5).
   Measure its body's top and front end.
4. Identify the clear tip with coloured contacts, white body, wider collar, ridged boot and
   cable. Keep the hand tilted slightly down from level with yaw along the plug toward the
   tip. Approach the boot straight down from above. In a wrist view use to_world on the
   middle of the white body's front for its height F. Depth on the clear tip can return
   the table (T3 t7 6.2). Use a side view or a pair for an uncertain edge.
5. Pick a straight part of the boot far enough back to leave the rigid plug exposed.
   Compare the distance from the planned grasp to the collar with the fingers' forward
   reach along the plug at this pitch. After closing, check the leading pad against the
   collar in the wrist view. Keep the pad behind the collar. If it would hit the panel
   first, set down and grasp farther back (L5 r5 t12-t25, T8 t17 6.3, untested as written).
   Check the close against the boot's width and read H, the actual grasp height at the
   pick, before lifting clear. Keep the pitch (T2-T4, T7-T9 12-22).
6. Port: the socket marked "<-->" (not the round power socket); heading perpendicular to two
   `to_world` points on the panel's bottom edge, into the router (L5 r5 t8, V1 r5 t3).
7. Measure socket height S on the panel beside the opening's middle in a zoomed head
   picture. Keep the tip short of the panel. Start at grasp height S + H - F with yaw
   along the heading and pitch as at the pick (T9 t28-t40 6.3). While clear of contact,
   compare robot.state() with the requested hand pose. Check the held front against S
   from the side. If a vertical miss persists in free space, correct by the observed
   front error once and recheck. Do not add the hand error again. A past reach gives no
   correction for this reach (probe L0 r5, untested as written).
8. From the wrist use to_world on the socket and plug front at the same height to remove
   the sideways error. Measure along the heading from the clear tip to the panel and from
   the tip to the white body's front. Check that the first wide shoulder and the leading
   pad are both clear. If an edge is hidden, change view before pushing (probe L0, L5 r5,
   T3 t35-t36 6.3, untested as written).
9. Make a straight contact=True push at this height and pitch. Start with the measured
   gap plus the exposed clear tip length, bringing the white body's front to the panel.
   This is an approach, not a depth estimate for the socket. Keep the shoulder and pads
   clear of the panel and stop for an obstruction (T9 t21-t26 6.2, untested as written).
10. Check the wrist view and the actual travel in robot.state(). If aligned and still
    moving in, follow with a short straight contact=True move within the visible space
    left before the shoulder or pads reach the panel. Recheck after each move. Stop on
    resistance or loss of clearance. Some second pushes barely moved the hand, others
    advanced it (T2 t31, T4 t33, T8 t33, T9 t32 12-22, untested as written). Keep holding
    while checking stability with robot.wait. Opening at the port let the plug slide out
    (L10 t15, V1 ns t17, V11 ns t19).
## Common failures and fixes
- Contacts still outside and no advance, or plug turning in the fingers (T2 t42-t52 6.2).
  Back straight off slowly while closed. Remeasure the held front and re-align in free
  space before trying again. If the pads touched first, return to step 5 (L5 r5 t12-t25).
- A blocked push can tip the hand and press it down. Never add this residual to the next
  push. Recheck away from the panel first (T2 t38, T4 t41, T9 t45-t46 6.3).
- Moves with the front pressed on the face lost the plug in earlier runs (L15 t20, t30, V6 sk t20,
  V16 sk t34, t42; probe L0, L5 r5); short slow back-offs kept it (T2 t42, T4 t31 6.2).
- A hand moved low beside the creeping plug pushed it off the table's near edge (V1 r5 t9-t11;
  T7 t11-t13 6.2; T9 t13 6.3n): rise first, then come down from straight above it.
- Closes a little under the width of the part between the pads carried (L5 r5 t6, t23; probe L0,
  L5 r5); a close near 0, well under or far over that width lost it (L5 t3, t10, L15, V6 sk t4,
  V6 ns t5, t10, V16 sk t12).
## Final checks
- Before contact check the port, hand, grip, pitch, pad clearance and held front in both
  height and sideways alignment. Correct only a measured miss in free space.
- Look for the contacts inside, the body seated against the opening and the alignment
  stable after the pause. Check actual travel against the remaining gap. Hidden contacts
  alone can be misleading (T3 t38 6.3). If seating is unclear, inspect from the side and
  report any remaining uncertainty. Do not push against a stop to test the fit.
