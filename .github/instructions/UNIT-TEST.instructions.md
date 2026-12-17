---
name: Unit Test Development Guidelines
description: Best practices and patterns for writing and maintaining unit tests in EmuFlight
applyTo: '**/src/test/unit/*.cc,**/src/test/unit/*.c,**/src/test/unit/*.h'
---

# Unit Test Development Guidelines for EmuFlight

## Core Philosophy

Unit tests in EmuFlight should:
- **Test behavior, not implementation details** — Use behavioral assertions to stay resilient across algorithm/filter changes
- **Be completely isolated** — Each test starts clean with no cross-test interference
- **Have zero production impact** — Test code lives in `src/test/unit/`. Production code that tests need uses `UNIT_TEST` (defined by `src/test/Makefile`) or `STATIC_UNIT_TESTED`, only where required
- **Be self-documenting** — Clear test names and assertions communicate intent without extensive comments
- **Prove the fix** — A bug-fix unit test fails without the fix and passes with it, where this is possible
- **Use specified values** — Take expected values from the specification (protocol bytes, documented limits, units), not from the output of the code under test
- **State the gaps** — Unit tests cannot verify drivers, sensors, DMA, interrupts or real-time timing. State which hardware tested the change and which paths were not tested

---

## Assertion Patterns

### ✅ Preferred: Behavioral Assertions

Use these patterns to test **what** the code does when the exact result depends on tuning (filters, PID, float math):

```cpp
// Test responsiveness — value changed from initial state
EXPECT_NE(initialValue, updatedValue);

// Test within tolerance — filters apply effects, use tolerance
EXPECT_NEAR(actual, expected, tolerance);

// Test direction/sign — positive output for positive input
EXPECT_GT(output, 0);
EXPECT_LE(duration, maxTimeMs);

// Test activation/deactivation
EXPECT_TRUE(isActive);
EXPECT_FALSE(isDisabled);
```

**Benefits:**
- Tests survive filter tuning
- Tests survive algorithm improvements
- Tests survive PID constant adjustments
- Clearer intent (what behavior are we validating?)

### ⚠️ Exact Value Assertions

Use `EXPECT_EQ` for values the specification defines: constants, protocol values, limits, counts, unit conversions. Avoid it for results that depend on tuning:

```cpp
// ✅ OK — Protocol frame header is always the same
EXPECT_EQ(frameHeader, 0x5A);

// ❌ AVOID — Magic number copied from the code's output, will break if filtering changes
EXPECT_EQ(gyroValue, 1234);

// ✅ OK — Count is deterministic
EXPECT_EQ(itemCount, 5);

// ✅ OK — Limit defined by the specification
EXPECT_EQ(clampedValue, MODULE_VALUE_MAX);
```

---

## Build and Registration

- Put the test in `src/test/unit/<name>_unittest.cc`. The file is found by wildcard (`TEST_SRC` in `src/test/Makefile`).
- Add a `<name>_unittest_SRC` entry to `src/test/Makefile`. It lists the production `.c` files under test (`$(USER_DIR)` is `src/main`) and any support `.c` in `src/test/unit` (`<name>_test_support.c`). It can be empty when the test needs no production `.c` file.
- Add `_DEFINES`, `_INCLUDE_DIRS`, `_CFLAGS` or `_LDFLAGS` only when the test needs them.
- `#include "platform.h"` in a unit test resolves to `src/test/unit/platform.h`, a test shim, because `-Iunit` comes before `-I../main`.
- The Makefile defines `UNIT_TEST` for every unit test build and uses `clang` and `clang++` by default.
- Unit tests build with `-Wall -Wextra -Werror`: `.cc` files with `-std=gnu++11`, `.c` files with `-std=gnu99`. A warning fails the build, and C++ features newer than C++11 are unavailable.
- Run `make clean_test && make test`. CI runs the same command.
- Run one unit test from `src/test`: `make test_<name>_unittest`. The repository root has rules only for `test` and `junittest`.
- Run all unit tests, not only the test for your file (see Stub Implementation Patterns).

---

## Limits

- Name each limit in the module header (`<MODULE>_<NAME>_MIN`, `_MAX`, `_SECONDS`) and use the name in the unit test.
- Pin the value of the name with `static_assert` in the `.cc` unit test (the `.c` files build as `gnu99`), so a change of the limit fails the build until the test is reviewed:

```cpp
static_assert(MODULE_VALUE_MIN == 200, "slowest allowed value is 2 m/s");
```

- Test each limit with one value at the limit (accepted) and one value just past it (clamped or rejected).
- A guard or counter that no real input can reach is dead code: remove it. A guard that real input can reach needs a unit test that reaches it.

---

## Test Isolation Infrastructure

### Pattern: Fake Time Management

For scheduler-based or timing-sensitive tests. About a third of the unit tests stub `micros()` (25 return `uint32_t`, 3 return `timeUs_t`, which is 32-bit unless `USE_64BIT_TIME` is set); the helper names differ per file:

```cpp
// Global fake time variable (at file scope in extern "C")
static uint32_t fakeMicros = 0;

// Reset at test start to ensure isolation
void resetFakeMicros(void) { 
    fakeMicros = 0; 
}

// Advance between calls to simulate time passage
void testAdvanceMicros(uint32_t delta) { 
    fakeMicros += delta; 
}

// Provide time to firmware
uint32_t micros(void) { 
    return fakeMicros; 
}

// Usage in test:
TEST(MyTest, TimingSensitive) {
    resetFakeMicros();  // Clean state
    
    // First operation
    doSomething();
    
    // Advance time
    testAdvanceMicros(100000);  // 100ms
    
    // Second operation with new time
    doSomethingElse();
    
    EXPECT_NE(state1, state2);
}
```

### Pattern: Fixtures

When several tests share setup, use a `TEST_F` fixture and reset state in `SetUp()`. The suite has 421 `TEST_F` cases against 491 `TEST` cases:

```cpp
class ModuleStateTest : public ::testing::Test {
protected:
    void SetUp() override {
        memset(&moduleState, 0, sizeof(moduleState));
    }
};

TEST_F(ModuleStateTest, BehaviorWhenX) {
    // runs from the state SetUp() made
}
```

### Pattern: Struct Initialization

Always explicitly initialize structs to prevent undefined behavior:

```cpp
// ✅ GOOD — Zero-initialized with clear intent
myStruct_t config = {};

// ✅ GOOD — Explicit memset for sentinel values
uint8_t buffer[SIZE];
memset(buffer, 0xFF, sizeof(buffer));  // 0xFF sentinels detect uninitialized

// ❌ AVOID — Assumes uninitialized memory is zero
myStruct_t config;  // Undefined!
```

---

## Stub Implementation Patterns

- A unit test links the real `.c` files of the code it tests and the modules it needs. It replaces each remaining function the code under test calls with a stub, defined in `extern "C"` in the test file. A function that the test links is never also stubbed.
- When you add a call to code that unit tests link, other unit tests can fail to link because they have no stub for it. Run all unit tests.
- Do not stub a peripheral or register to a value or timing that real hardware cannot produce.

### Simple Function Stubs

```cpp
// Empty function (for callbacks that aren't tested)
void stubCallback(void) { }

// Function with return value (sensible default)
uint32_t stubGetTime(void) { 
    return 0; 
}

// Function with output parameter
void stubGetMode(mode_t *modeOut) {
    if (modeOut) {
        *modeOut = MODE_IDLE;
    }
}

// Allocation stub (needs #include <stdlib.h>; no existing unit test uses one, add it only when the code under test allocates)
void* stubAlloc(size_t size) { 
    return malloc(size);  // Let malloc fail naturally if needed
}
```

### Controllable Stubs

```cpp
// Define at file scope in extern "C"
static uint32_t g_stubValue = 42;

uint32_t getValue(void) {
    return g_stubValue;  // The test sets the case it needs
}

// In test:
TEST(MyTest, UsesStubValue) {
    g_stubValue = 42;
    EXPECT_EQ(moduleUnderTestResult(), 42);
}
```

Define each function once: either the test links the real module, or the test defines the stub. A stub cannot fall back to the real function.

---

## Test File Structure

### Standard Header Section

```cpp
#include <stdint.h>
#include <string.h>
#include <stdbool.h>

extern "C" {
    #include "platform.h"
    #include "target.h"  // only when the test needs it
    
    // Module under test
    #include "path/to/module.h"
    
    // Stubs and test support
    void requiredStub1(void) { }
    uint32_t requiredStub2(void) { return 0; }
    
    // Global fake time
    static uint32_t fakeMicros = 0;
    void resetFakeMicros(void) { fakeMicros = 0; }
    void testAdvanceMicros(uint32_t delta) { fakeMicros += delta; }
    uint32_t micros(void) { return fakeMicros; }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"
```

### Test Organization

```cpp
// Logical grouping of related tests
TEST(ComponentName, BehaviorWhenX) {
    // Arrange — Setup initial state
    resetFakeMicros();
    component_t comp = {};
    componentInit(&comp);
    
    // Act — Perform operation
    componentDoSomething(&comp, inputValue);
    
    // Assert — Verify behavior
    EXPECT_NE(comp.state, INITIAL_STATE);
    EXPECT_NEAR(comp.output, expectedOutput, 5);
}

TEST(ComponentName, BehaviorWhenY) {
    // Similar structure for different condition
    resetFakeMicros();
    // ... test code ...
}
```

---

## Common Pitfalls and Solutions

### Pitfall: Exact Values From Code Output Break on Filter Changes

```cpp
// ❌ BAD — Breaks when Kalman filter tuning changes
TEST(SensorTest, Value) {
    sensor_t s = {};
    sensorInit(&s);
    sensorUpdate(&s, 1000);
    EXPECT_EQ(s.filtered, 987);  // Exact magic number!
}

// ✅ GOOD — Tests behavior, survives filter tuning
TEST(SensorTest, RespondsToInput) {
    sensor_t s = {};
    sensorInit(&s);
    
    uint16_t initial = s.filtered;
    sensorUpdate(&s, 1000);
    uint16_t updated = s.filtered;
    
    EXPECT_NE(initial, updated);  // Value changed
    EXPECT_NEAR(updated, 1000, 50);  // Within reasonable tolerance
}
```

Exact values are correct when the specification defines them (protocol bytes, limits, counts).

### Pitfall: Uninitialized Test Variables

```cpp
// ❌ BAD — Undefined behavior
TEST(ConfigTest, Load) {
    motorConfig_t config;  // Uninitialized!
    loadMotorConfig(&config);
    EXPECT_EQ(config.pwmFreq, 32);  // Might pass or fail randomly
}

// ✅ GOOD — Explicit initialization
TEST(ConfigTest, Load) {
    motorConfig_t config = {};  // Zero-initialized
    loadMotorConfig(&config);
    EXPECT_EQ(config.pwmFreq, 32);
}
```

### Pitfall: Cross-Test Interference

```cpp
// ❌ BAD — Shared state between tests
static int g_testValue = 0;

TEST(Suite, TestA) {
    g_testValue = 10;
    EXPECT_EQ(g_testValue, 10);
}

TEST(Suite, TestB) {
    EXPECT_EQ(g_testValue, 0);  // May fail if TestA ran first!
}

// ✅ GOOD — Each test resets state
static int g_testValue = 0;

void resetTestState(void) {
    g_testValue = 0;
}

TEST(Suite, TestA) {
    resetTestState();
    g_testValue = 10;
    EXPECT_EQ(g_testValue, 10);
}

TEST(Suite, TestB) {
    resetTestState();
    EXPECT_EQ(g_testValue, 0);
}
```

---

## Type Safety Best Practices

### Explicit Casting for Bit Operations

```cpp
// ❌ BAD — Implicit conversions, possible warnings
uint8_t byte = 0;
byte = telemetryBuf[0] << 8 | telemetryBuf[1];

// ✅ GOOD — Explicit casts show intent
uint16_t value = (uint16_t)telemetryBuf[0] << 8 | (uint16_t)telemetryBuf[1];

// ✅ GOOD — For clarity, assign intermediate
uint32_t combined = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | (uint32_t)buf[2];
```

### Named Constants Over Magic Numbers

```cpp
// ❌ BAD — What does 10 mean?
mAhDrawn = testValue / 10;
voltage = testVoltage * 10;

// ✅ GOOD — Intent is clear
constexpr int kMahScale = 10;    // 0.1mAh → 1mAh conversion
constexpr int kVoltScale = 10;   // 0.1V → 0.01V conversion
mAhDrawn = testValue / kMahScale;
voltage = testVoltage * kVoltScale;
```

---

## Scheduler-Driven Tests

For code that acts on a schedule, advance the fake time in steps, run the task and check the output. Stop at a try limit, so a missing output fails the test instead of hanging:

```cpp
static bool runTaskUntilOutput(int maxTries) {
    for (int i = 0; i < maxTries; ++i) {
        testAdvanceMicros(50000);  // 50 ms per step
        runTask();                 // the scheduled function under test
        if (outputReady()) {
            return true;
        }
    }
    return false;
}

TEST(ModuleName, ProducesOutput) {
    resetFakeMicros();
    ASSERT_TRUE(runTaskUntilOutput(8));
}
```

---

## File Header Template

Use this template for new test files:

```cpp
/*
 * This file is part of EmuFlight.
 *
 * EmuFlight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * EmuFlight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with EmuFlight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <string.h>

extern "C" {
    #include "platform.h"
    #include "target.h"  // only when the test needs it
    
    #include "module/under/test.h"
    
    // Stubs
    void stubFunction(void) { }
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

// Tests here
```

---

## Checklist for Writing Tests

- [ ] Test name clearly describes **behavior** tested (`TestAddsWhenConditionMet` not `Test1`)
- [ ] Each test is completely independent (reset all state at start)
- [ ] Expected values come from the specification; tuning-dependent results use behavioral assertions or a tolerance
- [ ] A bug fix has a unit test that fails without the fix, where this is possible
- [ ] Each limit has an at-limit and a past-limit unit test, and a `static_assert` that pins its value
- [ ] All structs are explicitly zero-initialized
- [ ] Stubs provided for every external function that the test does not link
- [ ] Test isolation infrastructure used (fake time, flags, etc.)
- [ ] Type casts are explicit for bit operations
- [ ] Magic numbers extracted to named constants
- [ ] Test file header is present with the license text
- [ ] Code follows existing test patterns in codebase
- [ ] No warnings on compilation (the build uses `-Werror`)
- [ ] No unit test is left `DISABLED_`; a disabled test verifies nothing
- [ ] All tests pass when run: `make clean_test && make test`
- [ ] The change states what the unit tests cannot verify

---

## When a Test Fails in CI

1. **Check assertions first** — Are they behavioral or exact values?
   - Exact values: check the value against the specification. Use `EXPECT_NEAR()` only when the result depends on tuning. Never relax an assertion only to make it pass
   - Behavioral: Verify test isolation (state reset properly)

2. **Check initialization** — All structs must be explicitly zero-initialized

3. **Check test isolation** — Did a previous test leave state behind?
   - Reset globals in test setup
   - Verify `resetFakeMicros()` called if timing-related

4. **Check dependencies** — Are all required stubs present?
   - Search for undefined references in error message
   - Add stub function to test file

5. **Check build environment** — Some tests may be platform-specific
   - Reproduce with `make clean_test && make test`

---

## References

- GTest documentation: https://google.github.io/googletest/
- EmuFlight test execution: `make clean_test && make test`
- When adding new tests: Follow pattern from existing tests in same file
- For questions: Check `src/test/unit/*.cc` for working examples

