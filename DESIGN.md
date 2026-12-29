# chalkwalk-vehicle -- Design

> Taken from the design of the game it was written in. Cited as DESIGN §N. "Prior": a value no source was found for, chosen and marked as such, to be
> replaced when one is. Where the text names a circuit, a stage or `Track`, `Driver`, `Parts`, `CarStyle`, it means that game's.

## 1. Shape

One `RaceCar` is a rigid body on four wheels, each a mass between two springs. `step(input, dt)` moves it a thousandth of a second. It asks a `Ground`
for the height and surface under a point, and owns the crank's speed; the engine's torque, turbo and gearbox are `chalkwalk::enginesound`'s, whose
synthesiser can follow it (`Controls::external`). Nothing here draws, reads files or makes a sound.

World: metres, Z up. Car: X ahead, Y left.

## 2. Tyres and ground

- **Tyre** (`Tyre.h`): Pacejka's Magic Formula, combined slip on a friction ellipse, with load sensitivity and a relaxation length (Tyre and Vehicle
  Dynamics, ch. 4). The figures are typical ones, not one tyre's.
- **Grounds** (`Surface.h`): thirteen, from typical published friction and rolling resistance.
- **Loose surfaces** (`Surface.h` loose, `Tyre.h` onSurface): on gravel, grass or dirt
  the tread ploughs the surface, so the force peaks at more slip and falls little past
  it (Wong, Theory of Ground Vehicles, ch. 1-2). Priors: the peak's slip stretched by
  1 + 1.5·loose, the shape factor taken toward a flat curve; loose 1 for a gravel trap,
  0.4 for the graded stage road, 0.3 for grass. Past the peak the force turns to point straight
  against the slide (Pacejka 3rd ed., 4.3.2), over a span that is a prior. What a soft surface
  adds to rolling resistance pushes on the car, not as a brake on the wheel. Road ABS keeps its
  tarmac threshold (why it lengthens stops on gravel, by 27% in NHTSA's tests, 7-9% here); traction control and the steering limit follow
  the surface. The computer driver switches stability control off on a stage, leaves
  more room to the edge and plans 1 − loose of its braking there (priors).

### 16.1 The picture (2026-12-21)

- **Ruts** (`Ruts`, 2026-12-25): sand and mud give way under the player's wheels, in cells of 12.5 cm. The n-th pass takes a rut to z1 n^(1/a), the multi-pass rule of forest and farm machines with a from 2 to 3 (2.5 here; read in a search's summary of
  Saarilahti's soil interaction model after Abebe, not in the papers), so the third pass makes 1.55 of the first and the eighth 2.3. A wheel that spins digs as if it had rolled as far as it slipped, and then has to climb out. The physics stands in the ruts, their walls
  included, and ground already pressed down takes up to half less work to cross. Five runs through the first sand leave 10 cm; the pickup off road still gets through. Drawn by lowering the ground's mesh and shading it from the same map, with the tread printed in the
  floor. A fresh start (Enter) levels them; R does not. **Priors**: 3 cm in sand and 3.5 in mud under 5 kN, depth with load^0.8, firm ground 22 cm down in sand and 10 below the mud's own ruts, a third of the soil heaped beside, half the drag, the darker floor.

## 3. Wheels, travel and tyre springs

- **Travel**, bump and droop at the front: 0.16 m stock, 0.11 track, 0.27 rally (the pickup about 0.30). The top rally
  class has been capped at 0.27 m since 2022; that came from a search extract of a trade article and is not checked
  against the rules.
- **A wheel is a mass** between two springs: the suspension's to the body, the tyre's to the ground. It moves
  only along the car's up axis; across it the car moves as one mass. Unsprung mass 3% of the car a corner (4.5% on the light
  car, 2.5% on the open-wheel car), tyre spring 220 kN/m (150, 250): priors, chosen so that a road car's wheel hops at
  10-16 Hz (course notes after Gillespie give 11-13 Hz for a saloon).
- The tyre spring follows the inflation pressure (§5).

## 4. Tyre temperature and wear

Two lumps for each tyre, tread and carcass, after Kelly & Sharp's racing-tyre model as extended by
W. J. West ("Optimal Tyre Management for a Formula One Car", University of Pretoria, 2020, eqs
3.67-3.87; constants fitted to a car's telemetry, tables B.1, B.4, B.5). Heat comes from sliding power and the
carcass's flexing and goes to the air, the road and through the sidewalls. Wear is a power of the
sliding power, plus graining when cold and blistering when hot. Slip is taken against each tyre's own peak, since
the constants belong to one that peaks at 8.5 degrees.
- Kept as printed though it contradicts the source's text: the share of the contact that sticks (0.3
  rolling, 0.8 at the limit). Reversed, a slick stayed at 40 C all lap.
- **Priors**: the windows of full grip (road 35-95 C, semi-slick 60-110, slick 60-105) and what is lost
  outside them; wear rates against the source's super-soft slick; grip lost with wear; sidewall cooling (West has
  none, and the carcass passed 160 C and climbed); cooling by water. The slick's window is a harder
  compound's than West's 90-105 C: these circuits work the tyres far less than his.
- Laps settle at 40-60 C on a road tyre (75-95 C in hard corners) and 45-62 C on the slick. Computer drivers feel the grip their tyres have.
- **The hour** (`vehicle/RoadHeat`, 2026-12-26): the air goes from 10.5 C before dawn to 20 in the afternoon (June averages, south-east England), and the
  road is a slab of asphalt worked through the day: sun (Kasten & Czeplak's clear sky), radiation, the air, conduction down to 0.4 m. The clouds'
  share is found so that the default hour keeps its 30 C (0.56 of a clear sun), so the reference laps stand. It gives 12.7 C at 4 h and 17.4 at 22 h. On the Grand Prix circuit
  the computer driver's flying lap is the same at 22 h as by day, and 0.4-0.5 s slower at 4 h (hatch and supercar; tread 41 -> 29 C, 49 -> 36).
  A wet road goes to the air's temperature as before. The Winter stage: air -3, road -5. **Priors**: asphalt's constants, the wind, the winter's day.
  Left out: cooler patches under single clouds. The whole night's 17 C on the road and 9 in the air move a tread by 13, so a few degrees of shade would move it by about one.

## 5. Tyre pressure and the contact patch

Each tyre's air is warmed by its carcass (§4) at a fixed volume, so its pressure follows the gas law; that turns GT3's published 1.40 bar
cold into the 2.00 bar hot its bulletins ask for, at 93 C. Each setup has a cold pressure and the carcass temperature it is chosen for, measured in
the simulation's own laps (road 55 C, semi-slick 58, slick 88); the pressure there is the design pressure, where the tyre is as it was before.
Off it (dp, the share over or under), after the Magic Formula 6.1 with published tyres' coefficients (sources in the header):
- vertical spring 1 + 0.71 dp; cornering stiffness down with pressure at a light load, up at a heavy one; stiffness along the wheel down;
  rolling resistance (and the heat of flexing) as p^-0.4, so a soft tyre warms and regains some pressure.
- contact length from the squash on that spring (MF-Swift): it sets the self-aligning trail and the patch the heat leaves by.
- **Priors**: grip best at the design pressure, 1.4% less at 20% off it (the two tyres disagree on the sign); every cold pressure but the GT3-like one;
  the air at the carcass's temperature. Not modelled: the relaxation length's change, uneven wear across the tread.
- The menu sets front and rear, up to 0.5 bar from the setup's (keys 1-4). The computer driver keeps a margin, so its laps hardly show the grip lost.

## 6. Bushes, the slipstream, side by side

- The bushes let the rear wheels toe and all wheels lean in proportion to the tyres' forces a moment ago (15 ms): degrees per kN in the spec, priors.
- Behind a car the air has lost the momentum its drag took: the deficit follows from its drag area and the wake's growth (Tennekes & Lumley, A First
  Course in Turbulence, ch. 4). Drag falls with the square of what is left; downforce falls more at the front than the rear (priors).
- Side by side (`vehicle/Air.h`, 2026-12-23) the car ahead gains drag and the one behind loses some. Gan, Fong and Ng (CFD Letters 12(7), 2020): a stock car
  half a length ahead drags 1.4-1.6 times as much, the one behind 0.85. Uystepruyst and Krajnovic (arXiv 1511.06220): a body with no spoiler gains 0.155 in Cd
  at a quarter of a width, 0.085 at 0.7. One curve lies between both, by frontal area; beyond 0.7 widths it is a prior. Not modelled: the sideways push and
  the turning moment of the same sources, and the drag a car loses to one close behind it.

## 7. How high a car stands

A setup's height moves the centre of gravity, the drawn body, the floor and nose that strike the ground, the hull in water, the seat and the lamps together (`bodyUp`, `modelZ()`). **Measured** from the models: each floor and nose. **Priors**: 20 mm down for track and drift,
10 for a tarmac stage, 30 up for gravel and snow, 50 (the pickup 70) for a 4x4 course, a single-seater 60 and 100; a nose's share of a blow (0.6; 0.3 on gravel, 0.4 off road, where plates stop short of the bumper); the bumper's give (0.3 of the floor's stiffness);
the hydraulic bump stops (the last 0.6 of the travel, four times the damper, above 1 m/s).

## 8. A single-seater's downforce

- **Three parts**: 41.3% from the floor and diffuser (the Ferrari F1-2000's, by Peter Wright, as [F1 Technical](https://www.f1technical.net/features/21667) gives it; read only in search results, the page refuses automated reading), 27% from the front wing and 32% from the rear (**priors**). By where they stand, 40% is on the front axle.
- **The front wing** by the gap under it over its chord (0.33 m, a prior): much more below a fifth, best at 0.09, stalling under it ([Zerihan & Zhang](https://eprints.soton.ac.uk/21339/); the 0.09 is [another study's](https://arxiv.org/pdf/2611.04571); both read only in search results). How much more (twice, at best) and how it fades: **priors**.
- **The floor** at six places from its front edge to the rear axle: more as it comes down, less once it chokes (Cooper et al., as search results summarise them; the papers could not be opened). The lengths (half its gain gone at 0.12 m, choked under 0.05 m with the plank's step) are **priors**.
- The air takes the wheelbase over the speed to follow, so quick hops are smoothed. Not in: the wing's flex, the wash of its own wheels, grass blades filling the gap.
- The computer's drivers plan on what it has at its setup's height, and on a loose road two thirds of that.

## 9. Creeping at idle

With the feet off the pedals an automated gearbox lets its clutch up a little and the idling engine nudges the car along
([US 8260513](https://patents.google.com/patent/US8260513), Ford's twin-clutch boxes; its torques are left to calibration). Here the clutch carries what pushes the car
with 0.06 of its weight in first (rolling takes 0.015), let up over 0.8 s, until the wheels turn as fast as the engine; then it locks, and
the idle control holds the car there: 6.3 to 11 km/h in first, by each car's idle and gearing. The push is a prior: SAE 2023-01-0620 measured it on 23 cars, but only its abstract
could be read. The same clutch torque pushes less in a high gear and more in low range; on a slope steeper than some 4% the car rolls back against the slipping clutch.
Either brake opens it (all of it by 0.15 of the pedal, a prior), and so does an engine pulled to 0.7 of its idle. A light throttle never has less
clutch than creeping. **The electric car** asks its motors for the same push, gone by 2 m/s (a prior; above walking pace the regeneration is left alone), at every level of regeneration but one pedal, which holds the car.
**The single-seater** (`creeps` false) stands: its idle would be 26 km/h. Reverse is refused over 1.5 m/s forwards, which is slower than most cars creep, so it is taken
on the brake; the screen says so when it is refused.

## 10. Damage

An impact is a point on the car, the push's direction and the closing speed, from three
sources: car-to-car contact (each car at its barrier-equivalent speed, the closing speed
times the other's share of the mass), the barrier's first touch (a tyre wall at 0.35),
and the posts and boards inside the barrier (`Track::obstacles`, a board at 0.3).

- **Crush**: Campbell's linear model (SAE 740565): nothing below 2.2 m/s, then 0.057 m
  per m/s (25 mm per mph), capped at 0.8 m. Repeated blows at one spot keep the deepest.
- **Dents**: up to 12, drawn by pushing the body's vertices in along the blow, with a fold
  pattern (a rendering choice); crumpled panels add up to 0.1 m² of drag (prior).
- **Suspension** (priors): a blow within 0.5 m of a wheel (0.6 m for an open wheel)
  bends it: toe 0.25 rad and camber 0.15 rad per m of knock; the corner breaks past
  0.12 m (0.05 m on an open-wheel car) and keeps 0.15 of its grip; camber costs ~1% grip
  per degree.
- **Aero** (priors): downforce is split between the axles (`aeroFront`, the static weight
  split by default); an open-wheel car's wing within 0.5 m of either end loses its share to
  4 cm of crush, a road car's splitter or spoiler to 0.3 m; wheel-to-wheel touches clip an
  open-wheel car's front wing.
- **Engine** (priors): a blow on the engine's end (a mid-engined car's tail, not its nose; its radiators stand in its sides,
  where 0.25 m of crush reaches them) past 0.25 m of crush leaves 0.6 of the
  power (cooling), past 0.5 m stops it. A computer car with its engine stopped or two
  corners broken retires; the drivers re-plan for the grip their damage leaves.
- **An electric car** (`Damage::setElectric`) has its own list in place of the engine's:
  - *High-voltage cut-off*: a blow as hard as 7.2 m/s (16 mph) into a rigid wall, the belted airbags' threshold (IIHS),
    from any side (the same figure for all sides is a prior). No drive or regeneration, only friction brakes, until repaired: a real car's
    needs a workshop. No published trigger for the contactors was found; that they go with the airbags is general practice.
  - *A motor out*: a broken corner pulls its driveshaft out, and through the open differential that axle's motor can drive neither wheel.
    The other carries on with its share of the torque and power; the dead axle brakes by friction alone. (A crash deep enough
    to reach a motor has tripped the cut-off long before.)
  - *Coolant lost*: a frontal blow of 0.15 m or more (prior). Nothing at once; the drive units (`DriveUnits`: 40 kJ/K, 500 W/K cooled,
    25 dry; full power to 120 C, a quarter from 150; all priors) reach their limit after ~4 minutes of hard driving.
  - *Battery struck from below* (priors): 5 cm of crush halves its power, 15 cm trips the cut-off. A rally car's skid plate guards it.
  - *Stiffer sides* between the wheels: 0.57 of Campbell's line, from two electric cars' crush on a pole at 32 km/h (235 mm, 2023 Hyundai
    Kona Electric, NHTSA M20234215; 206 mm, 2022 Kia Niro EV, M20224210). The pack itself is hurt past 0.40 m (simulations in SAE
    2025-01-8730, abstract only: whole at 50 km/h, slightly entered at 80).
  - The dead motor falls silent (`Controls::motorOn`, `motorTurns`). Not in: battery fire; hazard lights; a pack that slowly fails.

- **Brakes and driveline** (`RaceCar`, `CarStyle`): priors: ABS holds 0.95 of the tyre's peak slip;
  brake torque locks the wheels with a fifth in hand; stock tyres' friction by kind of car (1.02-1.15);
  wheel inertia by radius cubed; driveline efficiency 0.92, four-wheel drive 0.90 (Gillespie ch. 2:
  0.8-0.9 and up). Traction control allows 0.8 of the peak slip.
- **Body on the ground** (`RaceCar::step`): 14 points on the floor, waist and roof, each a spring and
  damper with sliding friction 0.4 (reconstruction practice: 0.4-0.5 g). Stiffness and damping priors.
  Each point takes its own blow as it lands, so a roll strikes the side, the roof and the other side.
- **Landings** (priors): a wheel that meets its bump stop faster than the corner stands
  (1.45 + 6.5 x travel m/s, about 2 for a road car; 6 for the rally setup, whose floor guards also
  pass on only 0.1 of a blow from the ground) bends its strut: 1 degree of toe and 2 of camber per m/s
  over; past 1.5 over the tyre goes flat, past 3 the corner breaks. Drivers take crests at up to 1.2
  times the take-off speed in a car built for it and stay on the ground in one that isn't.
- **Flat tyres** (priors): from a knock that pinches the tyre (0.07 m, 0.035 for an open wheel), a very
  hard landing, or a tread worn through: 0.6 of the grip, 0.12 rolling resistance, 5 cm lower.
- **Pieces** (`Parts`): a blow past 4 cm of crush throws shards of the car's paint and black plastic, and
  an open-wheel car its wing; they fall, slide, lie flat, and are knocked on by cars. They stay until a
  fresh start and do nothing to a car that hits them (a simplification).

## 11. Sparks and dirt

`RaceCar::takeRub` adds up the friction work of metal on something hard: the body's floor on tarmac and kerbs, its sides on concrete. `Sparks` throws one chip for each 60 J of it (above 5 m/s), dragged along with the car, falling, bouncing, out within
0.8 s; every car's within 200 m. Drawn as streaks as long as they fly in 1/60 s. The floor's scrape is heard as a wall's is , in full from a quarter of the car's weight on. All its constants are priors, from no measurement.

**What it showed**: the formula car's floor dragged on the road for 62 of 90 s of the grand prix circuit and 82 on the speedway, at 40 to 80 kW: it stood level, 50 mm up at both ends (a prior), and its whole width touched. Now:
- the plank is 35 mm up at the front axle and 78 at the rear (published static heights: 30-35 and 75-80), 0.3 m wide, from 0.33 m behind the front axle to the rear one, the rest of the floor 50 mm above it
  (FIA Formula One technical regulations 2000, 3.12 and 3.13);
- third springs of 350 and 150 kN/m (80 and 100 before): priors, set so that the plank only brushes the road, as a car may wear 1 mm off it in a race;
- 25 mm more on the speedway, whose banking presses it down (a prior).
It now touches for 2.4 s of 90 on the grand prix circuit, 0.2 on the Harbour, 4.7 on the speedway, and is faster on the straights by what the dragging took. No road car's floor touches in a clean lap.

Each car keeps the soil each of its wheels has thrown (behind that wheel, and on the tail
from the rear ones) and a film of dust, most of it low down and on the tail, as the
literature on soiling finds (Gaylard, Kirwan & Lockerby 2017). Grass throws soil; gravel and
the stage's road, dust when dry and mud when wet; clean tarmac nothing. Rain washes it off
exponentially with the depth fallen (the form of Sartor & Boyd's street wash-off, 0.18 per
mm), more at speed, when a car drives into more rain, and runs what is left into streaks.
Priors: every distance a coat takes to build up, paint letting go three times as easily as a
street, caked soil at 0.6 of the dust's rate, all the colours. It is for the picture only:
no weight, no drag. A new session starts clean.
