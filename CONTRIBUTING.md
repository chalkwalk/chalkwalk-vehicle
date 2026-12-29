# Contributing

The library is MIT; contributions are accepted on those terms.

1. Read `PRINCIPLES.md`, and the gate at its top: bring a source or a measurement.
2. Read other simulators for ideas and sources, then write from the source. Don't translate their code or copy their constants.
3. For a change to how cars drive, open an issue first. For fixes, just open the pull request.

    git clone https://github.com/chalkwalk/chalkwalk-vehicle
    cd chalkwalk-vehicle
    git submodule update --init --recursive --checkout
    cmake -B build && cmake --build build -j4
    ctest --test-dir build --output-on-failure
