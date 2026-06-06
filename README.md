# Multi-Process Elevator Control System

**Unit:** CAB403 — Systems Programming, QUT  
**Grade:** 35 / 40  
**Language:** C (C99/POSIX)  
**Platform:** Linux  

A multi-process elevator dispatching system built entirely in C, communicating over TCP/IP and POSIX shared memory. Five independent executables collaborate to simulate a real elevator network.

---

## Architecture

```
┌──────────┐   TCP    ┌────────────┐   TCP    ┌──────────┐
│   call   │ ──────► │ controller │ ◄──────── │   car    │ ×N
└──────────┘          └────────────┘           └────┬─────┘
                                                     │ shared mem
                                              ┌──────┴──────────┐
                                              │    internal      │
                                              │    safety        │
                                              └─────────────────┘
```

| Component    | Role |
|-------------|------|
| `car`        | Controls a single elevator car — door states, floor travel, TCP registration with controller |
| `controller` | Single-instance network scheduler; dispatches cars to serve floor calls |
| `call`       | Command-line call pad — simulates a user pressing a floor button |
| `internal`   | In-car controls — open/close doors, emergency stop, service mode |
| `safety`     | MISRA-C safety monitor; watches shared memory for unsafe states and intervenes |

---

## Build

Requires GCC and the POSIX real-time library (`librt`). Tested on Ubuntu 22.04+.

```bash
make          # builds all five components
make car
make controller
make call
make internal
make safety
make clean    # removes executables
```

---

## Usage

```bash
# Start a controller (port 3000)
./controller

# Start two elevator cars
./car Alpha 1 10 500   # name=Alpha, floors 1–10, 500ms travel delay
./car Beta  1 10 500

# Send a call (floor 2 → floor 7)
./call 2 7

# Open/close doors on a specific car
./internal Alpha OPEN
./internal Alpha CLOSE

# Run safety monitor for a car
./safety Alpha
```

---

## Key Design Details

**Shared memory struct (`car_shared_mem`):**
- Process-shared pthread mutex + condition variable
- Current floor, destination floor, status string
- Boolean control flags (open/close request, emergency, service mode)
- Designed for safe concurrent access from `car`, `internal`, and `safety` simultaneously

**Concurrency model:**
- Each car runs multiple threads: door state machine, controller listener, floor traveller
- `ctrl_lock` mutex protects the TCP socket to the controller
- SIGINT handler sets `shutting_down` flag; threads check this and exit cleanly, then unlink shared memory

**Protocol:**
- 16-bit unsigned integer (network byte order) length-prefixed messages over TCP
- ASCII message strings (not NUL-terminated)
- Controller dispatches `CAR <name>` reply to call components; cars send status updates as floors change

**Safety component:**
- Written to MISRA C standard
- Monitors shared memory continuously; triggers emergency stop on unsafe state transitions (e.g. doors open while moving)

---

## Notes

This was an individual assignment with no AI-permitted code generation. The constraint was part of the assessment; all logic was written from scratch.

