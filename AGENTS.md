# AGENTS.md

Code and contributor conventions for EmuFlight. This file holds rules only.

## MSP and configurator

- **Version:** `API_VERSION_MAJOR`, `API_VERSION_MINOR` and `API_VERSION_PATCH` are in `src/main/interface/msp_protocol.h`.
- **Bump rule:** each MSP feature bumps `API_VERSION_PATCH` once. `API_VERSION_MINOR` bumps once per firmware release; that bump resets `API_VERSION_PATCH` to 0.
- **Configurator limit:** the configurator refuses full UI on firmware whose `major.minor.patch` is above its own `max_msp` (in the configurator's `package.json`). The CLI tab and DFU flashing stay available.
- **Firmware range check:** a new or changed MSP set handler decodes each received value (signed where the setting is signed) and converts it to the stored unit, then clamps it to the setting's CLI range: `constrain(<stored value>, <MODULE>_<NAME>_MIN, <MODULE>_<NAME>_MAX)`. When the wire and stored units match, `<stored value>` is `sbufRead*(src)`. A helper that converts and clamps is equivalent (`mspCompassDeclinationToStored()`). The CLI setting, the CMS menu and the MSP handler use the same range defines.
- **Configurator range:** a change to a setting's range or an MSP clamp needs the matching configurator input range in the same round. The configurator gates it by API version (`semver.gte`), so older firmware keeps its old range.
- **Label:** apply the `MSP` label to any issue or PR that changes `msp.c`, `msp_box.c` or an MSP response format.

## Build and unit tests

- **Build:** `make -j<N> <TARGET>`. CI builds every supported target (`make/targets.mk` lists the unsupported ones).
- **Unit tests:** gtest (Google Test) in `src/test/unit/*_unittest.cc`; run `make clean_test && make test`. When a task settles, review every added or changed unit test against `.github/instructions/UNIT-TEST.instructions.md` (rules, registration, patterns). That file is detailed: read it for the review, do not import it.
- **PG versions:** bump the parameter-group version when a stored struct layout changes. A planned series of changes to one group may share a single bump only when no build between its first and last change is flashed: `pgLoad` matches the version alone, so a configuration saved by an intermediate build loads into a later layout with the same version.

## Code conventions

- **Named constants:** a limit, range or count is a `#define` or enum, never a repeated inline number. New code follows this; old inline numbers move to names when the code is touched.
- **Limit names:** name a tuning or sanity limit in the module header as `<MODULE>_<NAME>_MIN`, `_MAX` or `_SECONDS`. `settings.c`, the CMS menu and MSP use the name. The unit test uses the name and pins its value with `static_assert`.
- **License header:** start each new `.c` and `.h` file with the header from `DEFAULT_LICENSE.md`. A file ported from another project keeps its license text; `CONTRIBUTING.md` has the second-line wording.
- **Operator precedence:** parenthesise a `?:` inside arithmetic; `x + (c) ? a : b` parses as `(x + c) ? a : b`.

## Generated docs

- **CLI reference:** `docs/CLI/parameters-reference.md` is generated; never hand-edit it.
- **Regeneration:** after a change to any generator input (`settings.c`, `settings.h`, `cli.c`, `debug.c`, `current.c`, `voltage.c`, `msp_protocol.h`, `version.h`, or a constant used in a setting range), run `python3 docs/gen_cli_docs.py` and commit the result.
- **Unresolved ranges:** the generator resolves constants to values. A range it cannot resolve stays a name: a build-dependent count, a cast, unsigned arithmetic, or a macro whose body has an operator outside parentheses.
