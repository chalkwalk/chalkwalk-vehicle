# chalkwalk-vehicle

The physics of a car, from published figures: tyres (combined slip, heat, wear, pressure), suspension, differentials, brakes, aerodynamics,
damage, and thirteen kinds of ground from tarmac to deep mud. The engine is `chalkwalk::enginesound`'s, so what drives the car is what is heard.
C++17, no graphics.

The physics asks a track only what `vehicle/Ground.h` says: the height and the surface under a point and, if there are any, the walls
and the things that stand about. `tests/drive.cpp` is a whole small example, with a ground of its own.

    race::FlatGround ground;
    race::RaceCar car(spec, engine, gearbox, ground);
    car.reset({0, 0, 0}, heading);
    race::RaceInput in;
    in.throttle = 1.f;
    car.step(in, 0.001f);          // a thousandth of a second at a time

World: metres, Z up. Car: X ahead, Y left. The default `RaceCarSpec` is a 1300 kg coupé.

    git clone https://github.com/chalkwalk/chalkwalk-vehicle
    cd chalkwalk-vehicle
    git submodule update --init --recursive --checkout
    cmake -B build && cmake --build build -j4 && ctest --test-dir build

In your own project: `add_subdirectory(extern/vehicle)` and link `chalkwalk::vehicle`. If the project has `chalkwalk::enginesound` already, that one is
used.

`DESIGN.md` says how each part works and where its figures come from; what no source was found for is marked a prior. It was written for the racing game
Cold Intake, where most of its behaviour is tested. Built and tested on Linux, Windows and macOS and, with the game, in Chrome.

MIT licence.
