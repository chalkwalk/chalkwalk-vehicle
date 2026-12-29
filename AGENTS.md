# chalkwalk-vehicle -- notes for agents

A car's physics, C++17, no graphics. Read `PRINCIPLES.md`, `GOALS.md`, `DESIGN.md` (cited as `DESIGN §N`), then `ROADMAP.md`.

- `include/vehicle/`, `src/`: the library. `RaceCar` is the car; `Ground.h` is all it asks of a world.
- `tests/`: doctest, and `drive.cpp`, which is also the example.
- `extern/enginesound`: the engine and turbo. In a project that has `chalkwalk::enginesound` already, that one is used.

      cmake -B build && cmake --build build -j4 && ctest --test-dir build

Every new constant cites its source beside it, or is marked a prior. The game (Cold Intake) tests most of the behaviour, with its cars and circuits: a
change here is not done until its tests pass too.
