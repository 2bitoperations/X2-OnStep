# AGENTS.md — OnStep X2 Mount Plugin

## Project Overview

TheSkyX X2 mount driver plugin for OnStep telescope controllers. C++ shared library
communicating via LX200-compatible serial protocol. Targets Linux (.so), macOS (.dylib),
and Windows (.dll). Author: Rodolphe Pineau / RTI-Zone.

**IMPORTANT:** This is an **open source project!**.
All contributions are voluntary assistance from AI agents in conversation with a user.
**You MUST ask for explicit confirmation before pushing ANY changes to the remote repository,
including branches and tags.** Do not assume permission to push—always verify with the user first.

### Architecture (3 files)

- **`OnStep.h/cpp`** — Hardware driver. Serial command/response, coordinate conversion,
  mount state machine (tracking, slewing, parking, homing). All LX200 protocol here.
- **`x2mount.h/cpp`** — X2 SDK adapter. Implements TheSkyX interfaces (SlewTo, Sync,
  Park, Unpark, TrackingRates, OpenLoopMove, AsymmetricalEquatorial, etc.).
  Delegates to `OnStep` instance via `m_OnStep`. All methods acquire `X2MutexLocker`.
- **`main.h/cpp`** — Plugin factory. `sbPlugInFactory2` creates `X2Mount` instances.

### Protocol references

The ZWO AM-series command spec (v2.1) and notes on undocumented commands are in INDIGO's ASI mount driver,
https://github.com/indigo-astronomy/indigo/tree/master/indigo_drivers/mount_asi (`ZWO_Mount_communication_protocol_v2.1.pdf`).
INDI's AM5 driver (`lx200am5.cpp`, https://github.com/indilib/indi/tree/master/drivers/telescope) is a second implementation to compare against.
Check ZWO command formats and reply framing there before changing `ZWOMount`.

### Key dependencies

- TheSkyX X2 SDK: `../../licensedinterfaces/` (relative path, not in this repo)
- `StopWatch.h` — Timer utility (third-party, BSD license, do not modify)

## AI Code Change Policy

After making any code change, **always run `make clean && make` before claiming the change is complete.** The build must pass with no new errors. Warnings are acceptable only if they existed before your change. Do not report a fix as done until this step succeeds.

### Binary Disassembly & Reverse Engineering
**Always confirm what architecture a binary was compiled for before attempting to draw conclusions from its disassembly.** This project frequently switches between `amd64` and `arm64` targets. Making assumptions about the instruction set will lead to incorrect reverse engineering. Use `file <binary>` or `readelf -h <binary>` to verify the architecture first.

## Build Commands

### macOS

Build with Xcode from the command line:

```bash
xcodebuild clean && xcodebuild
```

Output: `build/Release/libOnStep.dylib`

The Xcode project requires the X2 SDK headers at `../X2-Examples/licensedinterfaces/` relative
to the project root (i.e. a sibling `X2-Examples` directory). `HEADER_SEARCH_PATHS` is set to
`$(SRCROOT)/../X2-Examples/licensedinterfaces` so the SDK's own relative includes resolve correctly.

### Linux

```bash
make clean    # Remove build artifacts
make          # Produces libOnStep.so
```

| Output | OS flag | Link flags |
|--------|---------|------------|
| `libOnStep.so` | `-DSB_LINUX_BUILD` | `-shared -lstdc++` |

The Makefile also validates `OnStep.ui` with `uic` before compiling if `uic` is on `PATH`.

### Windows

Use Visual Studio solution in `libOnStep/` — produces `libOnStep.dll` (32 & 64-bit).

### macOS packaging and installation

After `xcodebuild`, create the installer package and install it:

```bash
cd installer
./build.sh                                        # creates OnStep_X2.pkg
sudo installer -pkg ./OnStep_X2.pkg -target /     # installs via macOS pkg mechanism
```

`build.sh` copies the compiled dylib and resources into a staging directory, then calls
`pkgbuild` to produce `OnStep_X2.pkg`. The package's `postinstall` script locates TheSkyX
and copies all files into the correct plugin directory.

For signed/notarized distribution, use `build_notarize.sh` instead (requires `app_id_signature`,
`installer_signature`, and `AC_PROFILE` environment variables).

**Installed files** (all copied to the mount plugin directory):
- `libOnStep.dylib` / `libOnStep.so` — the driver shared library
- `OnStep.ui` — settings dialog layout
- `OnStep.png`, `ZWO.png` — logos
- `mountlist OnStep.txt` — mount name list (copied to TheSkyX Miscellaneous Files)

### Linux installation

```bash
./installer/install.sh    # copies libOnStep.so and resources into TheSkyX plugin directory
```

The script auto-detects the TheSkyX install path and the correct plugin subdirectory
(`PlugIns64`, `PlugInsARM64`, `PlugInsARM32`, or `PlugIns`).

## Testing

**No test framework.** No unit tests exist. Verification is manual against live hardware.


### UI File Validation

Before committing or building changes to `.ui` files, validate their XML structure. Merge conflicts often silently break `.ui` files. Use the Qt User Interface Compiler (`uic`) to catch syntax errors and ensure the UI definition is valid:

```bash
uic OnStep.ui > /dev/null
```
If the command outputs nothing and exits with a `0` status, the syntax is intact. If it fails, it will print a parse error indicating the line number and exact nature of the malformed XML tags, which you must manually fix in `OnStep.ui`.

**Dependencies:**
`uic` is provided by the Qt5 base development tools. To install it on Debian/Ubuntu systems, run:
```bash
sudo apt-get update && sudo apt-get install -y qtbase5-dev-tools qtchooser
```


To enable debug logging, uncomment in `OnStep.h`:
```cpp
#define PLUGIN_DEBUG 2   // 1 = errors only, 2+ = full trace
```
Log writes to `~/OnStepLog.txt` (Linux/macOS) or `%HOMEDRIVE%%HOMEPATH%\OnStepLog.txt` (Windows).

## Code Style

### Language & Standard

- **C++11** (`-std=gnu++11`). Do not use C++14/17/20 features.
- Compile with `-Wall -Wextra`. Fix all warnings.

### Naming Conventions

| Element          | Convention                | Example                          |
|------------------|---------------------------|----------------------------------|
| Class            | PascalCase                | `OnStep`, `X2Mount`, `CStopWatch` |
| Member variable  | `m_` + Hungarian prefix   | `m_bIsConnected`, `m_dRa`, `m_nPortSpeed`, `m_sPort` |
| Local variable   | Hungarian prefix          | `nErr`, `sResp`, `dRa`, `bComplete` |
| Method (public)  | camelCase                 | `getRaAndDec()`, `startSlewTo()` |
| Method (private) | camelCase                 | `sendCommand()`, `readResponse()` |
| Constants/macros | UPPER_SNAKE_CASE          | `MAX_TIMEOUT`, `SERIAL_BUFFER_SIZE` |
| Enum values      | UPPER_SNAKE_CASE          | `PLUGIN_OK`, `NOT_CONNECTED` |

**Hungarian prefixes:** `b` = bool, `n` = int, `d` = double, `s` = string, `ss` = stringstream,
`p` = pointer, `v`/`sv` = vector, `c` = char, `ul` = unsigned long.

### Formatting

- **Indentation:** Tabs (not spaces).
- **Braces:** Opening brace on same line as statement. Closing brace on own line.
- **Single-statement if:** No braces (codebase convention, maintain consistency).
- **Spacing:** Space after `if`/`for`/`while`, no space before `(` in function calls.
- **Line width:** No strict limit; long lines are acceptable (debug logging, stream chains).

```cpp
// Canonical pattern
if(nErr) {
    return nErr;
}

if(!m_bLinked)
    return ERR_NOLINK;
```

### File Organization

- Use `#pragma mark - Section Name` to separate logical sections.
- Header guards: `#ifndef __ClassName__` / `#define __ClassName__` (double underscore style).
- Also include `#pragma once` after the `#ifndef`.
- System includes before project includes. SDK includes use relative paths.

### Includes (order)

```cpp
// 1. Own header
#include "OnStep.h"
// 2. C standard headers
#include <stdio.h>
// 3. C++ standard headers
#include <string>
#include <vector>
// 4. SDK interfaces (relative path)
#include "../../licensedinterfaces/sberrorx.h"
// 5. Local project headers
#include "StopWatch.h"
```

### Error Handling

- **Return codes, not exceptions.** Every function returns `int` (0 = success).
- Use `OnStepErrors` enum: `PLUGIN_OK`, `NOT_CONNECTED`, `COMMAND_FAILED`, `COMMAND_TIMEOUT`, etc.
- SDK error codes: `SB_OK`, `ERR_NOLINK`, `ERR_CMDFAILED`, `ERR_COMMNOLINK`, etc.
- On failed serial comms, set `m_bIsConnected = false` and return error.
- The only exceptions allowed are in `std::stod()` conversions — always wrap in `try/catch`.

```cpp
int nErr = PLUGIN_OK;
nErr = sendCommand(":GVN#", sResp);
if(nErr) {
    return nErr;       // propagate, do not swallow
}
```

### Serial Communication Pattern

All mount communication goes through `sendCommand()` → `readResponse()`:

```cpp
// Standard command (response ends with '#')
nErr = sendCommand(":GRH#", sResp);

// Short response (single byte, no '#' terminator)
nErr = sendCommand(":MS#", sResp, MAX_TIMEOUT, SHORT_RESPONSE, 1);

// Fire-and-forget (no response expected)
nErr = sendCommand(":Q#", sResp, 0);
```

After commands that modify mount state, add a delay:
```cpp
std::this_thread::sleep_for(std::chrono::milliseconds(100));
```

### Debug Logging

Guard all debug output with runtime level checks against `m_nDebugLevel`. Do **not** use `#if defined PLUGIN_DEBUG` preprocessor guards for logging — that is a compile-time switch and is not how this codebase works.

In `OnStep.cpp` / `ZWOMount.cpp`, write directly to `m_sLogFile`:

```cpp
if(m_nDebugLevel >= 2) {
    m_sLogFile << "["<<getTimeStamp()<<"]"<< " [methodName] message" << std::endl;
    m_sLogFile.flush();
}
```

In `x2mount.cpp`, delegate to `m_pMount->log()` (which unconditionally writes; the caller is responsible for the guard):

```cpp
if(m_nDebugLevel >= 2)
    m_pMount->log("[methodName] message");
```

- Level 1 (`m_nDebugLevel >= 1`): Errors only.
- Level 2 (`m_nDebugLevel >= 2`): Full trace (function entry, values, flow).
- Level 3 (`m_nDebugLevel >= 3`): Byte-level serial I/O.
- Always `flush()` after writing to `m_sLogFile` directly.

#### Log format requirements

**Function entry** — every function must log entry at level 2, including any input arguments:
```cpp
m_sLogFile << "["<<getTimeStamp()<<"] [homeMount] Called. bForce=" << (bForce?"Yes":"No") << std::endl;
```
For void/no-arg functions: `"[methodName] Called."` is sufficient.

**Return values and computed results** — log at level 2 before returning:
```cpp
m_sLogFile << "["<<getTimeStamp()<<"] [isHomingDone] bIsHomed=" << (bIsHomed?"Yes":"No") << std::endl;
```

**Internal state changes** — log old and new value at level 2:
```cpp
m_sLogFile << "["<<getTimeStamp()<<"] [homeMount] m_bHasBeenHomed: " << (m_bHasBeenHomed?"Yes":"No") << " -> No" << std::endl;
```

**Errors** — always log at level 1 with the error code:
```cpp
m_sLogFile << "["<<getTimeStamp()<<"] [homeMount] sendCommand error " << nErr << std::endl;
```

Summary table:

| What to log               | Level | Format |
|---------------------------|-------|--------|
| Function entry (+ inputs) | 2     | `[fn] Called. arg=val` |
| Return value / result     | 2     | `[fn] returnVar=val` |
| State change              | 2     | `[fn] field: oldVal -> newVal` |
| Error                     | 1     | `[fn] <context> error <nErr>` |

### X2 Interface Pattern

All X2Mount methods that access hardware must:
1. Check `m_bLinked` — return `ERR_NOLINK` if not connected.
2. Acquire mutex — `X2MutexLocker ml(GetMutex());`
3. Delegate to `m_OnStep` — never talk to serial directly.

```cpp
int X2Mount::someMethod() {
    int nErr = SB_OK;
    if(!m_bLinked)
        return ERR_NOLINK;
    X2MutexLocker ml(GetMutex());
    nErr = m_OnStep.doSomething();
    if(nErr)
        return ERR_CMDFAILED;
    return nErr;
}
```

For `const` methods that need non-const access:
```cpp
X2Mount* pMe = (X2Mount*)this;
X2MutexLocker ml(pMe->GetMutex());
```

### Configuration / Settings

INI keys defined as macros in `x2mount.h`:
```cpp
#define PARENT_KEY           "OnStepMount"
#define CHILD_KEY_PORT_NAME  "PortName"
// etc.
```

Read/write via `m_pIniUtil->readInt()` / `m_pIniUtil->writeInt()`.

## Mount Safety Rule

**Never move the mount unless the user has explicitly requested it.**

- Do not home the mount automatically on connect or disconnect.
- Do not unpark the mount automatically on connect or disconnect.
- `Connect()` may query mount state (`:GU#`, `:Gps#`, etc.) but must not send any motion command (`:hC#`, `:hP#`, `:hR#`, `:Spu#`, `:MS#`, `:MA#`, etc.).
- `Disconnect()` must not send motion commands — only stop tracking (`:Td#`) and close the serial port.
- If the mount reports it is already in the desired state (e.g. already homed, already parked), log the fact and return `PLUGIN_OK` — do not re-issue the motion command.

## Common Pitfalls

- **WiFi latency:** OnStep WiFi can take up to 1600ms to respond. Default `MAX_TIMEOUT = 2000`.
- **Inter-command delay:** 150ms minimum between serial commands (`INTER_COMMAND_DELAY_SECONDS`).
  Exception: ZWO uses no gap (`interCommandWaitMs()` = 0) and sends `:Mx#`/`:Qx#` via `sendMotionCommand()`.
  Guide moves are 10–60 ms; a gap inside the X2 mutex stretches each one by ~100 ms.
- **Retry on failure:** For coordinate reads (`getRaAndDec`, `getAltAndAz`), retry once
  after 200ms sleep, then return cached values with `PLUGIN_OK` (graceful degradation).
- **Platform guards:** Use `#ifdef WIN32` for platform-specific code, `SB_LINUX_BUILD` for Linux.
- **Do not modify** `StopWatch.h` — third-party BSD-licensed utility.
