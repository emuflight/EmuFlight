# AGENTS.md

Code and contributor conventions for EmuFlight. This file holds rules only. The unit-test rules are in `.github/instructions/UNIT-TEST.instructions.md`; follow them for every test.

## Protocol, test and build

- **MSP version:** `API_VERSION_MAJOR`, `API_VERSION_MINOR` and `API_VERSION_PATCH` are in `src/main/interface/msp_protocol.h`. The configurator refuses full UI on firmware whose `major.minor.patch` is above its own `max_msp` (set in the configurator's `package.json`). A major, minor or patch bump must land together with the configurator's `max_msp` change. The refusal locks the older configurator to the CLI tab (for example on 1.55.0); it does not gate DFU flashing.
- **Patch policy:** each backward-compatible MSP feature bumps `API_VERSION_PATCH` once; it resets to 0 on a minor bump. A non-additive MSP change (a changed or removed field) raises `API_VERSION_MINOR`.
- **MSP label:** apply the `MSP` label to any issue or PR that changes `msp.c`, `msp_box.c` or an MSP response format.
- **Tests:** Google Test in `src/test/unit/*_unittest.cc`, auto-discovered by `src/test/Makefile`; run `make test`. Follow `UNIT-TEST.instructions.md`.
- **Build:** `make -j<N> <TARGET>`; `make test` for unit tests; CI builds every supported target (`make/targets.mk` lists the unsupported ones) in 16 groups, plus separate `test` and `sitl` jobs.
- **PG versions:** bump the parameter-group version when a stored struct layout changes.

## Code conventions

- **Limits and ranges:** name a tuning or sanity limit as a `#define` in the module header (`<MODULE>_<NAME>_MIN`, `_MAX`, `_SECONDS`). `settings.c`, the CMS menu and MSP use the name, not a repeated literal. The unit test uses the name and pins its value with `static_assert`.
- **MSP range checks:** a new or changed MSP set handler constrains each received value to the CLI range, as Betaflight master does with `sbufRead*Constrained` and shared range defines. A change to a setting's range or an MSP clamp needs the matching configurator input range in the same round, gated by the API version (`semver.gte`) so older firmware keeps its old range.
- **Test registration:** add `<name>_SRC`, `_DEFINES`, `_INCLUDE_DIRS`, `_CFLAGS` and `_LDFLAGS` entries in `src/test/Makefile`; the `unit/*.cc` file is found by wildcard.
- **Tests that can fail:** a counter or guard that cannot trip in real use needs a test that reaches it, and a mutation check (change the limit, the test must fail).
- **Operator precedence:** parenthesise a `?:` inside arithmetic; `x + (c) ? a : b` parses as `(x + c) ? a : b`.
- **Named constants:** use a `#define` or enum for a limit, range or count, never a repeated inline number. New code follows this; old inline numbers move to names when the code is touched.
- **Generated CLI reference:** `docs/CLI/parameters-reference.md` is generated; never hand-edit it. After a change to any input of the generator (`settings.c`, `settings.h`, `cli.c`, `debug.c`, `current.c`, `voltage.c`, `msp_protocol.h`, `version.h`, or a constant used in a setting range), run `python3 docs/gen_cli_docs.py` and commit the result. The generator prints range values, not constant names; a range it cannot resolve (build-dependent, a cast, or unsigned arithmetic) stays a name.
