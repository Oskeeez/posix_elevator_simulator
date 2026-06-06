# posix-elevator-simulator

A multi-process elevator dispatching system written in C for Linux. Five independent executables collaborate over TCP/IP and POSIX shared memory to simulate a real elevator network - scheduling cars, managing door states, and handling safety conditions concurrently.

## Components

| Executable | Role |
|------------|------|
| `car` | Controls a single elevator car - door state machine, floor travel, TCP registration with the controller |
| `controller` | Single-instance network scheduler - dispatches cars to serve incoming floor calls |
| `call` | Command-line call pad - simulates a user requesting a floor |
| `internal` | In-car controls - open/close doors, emergency stop, service mode |
| `safety` | Per-car safety monitor written to MISRA C standard - watches shared memory and intervenes on unsafe state transitions |

## Build

Requires GCC on Linux (tested Ubuntu 22.04+).

```bash
make           # builds all five components
make car
make controller
make call
make internal
make safety
make clean
```

## Usage

```bash
# Start the controller
./controller

# Start two cars
./car Alpha 1 10 500   # name, lowest floor, highest floor, travel delay (ms)
./car Beta  1 10 500

# Send a floor call
./call 2 7

# Operate a car's doors manually
./internal Alpha OPEN
./internal Alpha CLOSE

# Start the safety monitor for a car
./safety Alpha
```

## Design

**Shared memory struct (`car_shared_mem`):**
Each car exposes a shared memory region holding a process-shared mutex and condition variable, current and destination floor, status string, and boolean control flags. This lets `car`, `internal`, and `safety` operate concurrently on the same car state without data races.

**Concurrency:**
Each car runs multiple threads - door state machine, controller listener, and floor traveller. A dedicated mutex protects the TCP socket to the controller. SIGINT sets a shutdown flag that all threads check before exiting cleanly, after which shared memory is unlinked.

**Protocol:**
Messages are length-prefixed with a 16-bit unsigned integer (network byte order) followed by a non-terminated ASCII string. The controller replies to call requests with the name of the dispatched car; cars send status updates as their floor and door state change.

**Safety:**
The safety component polls shared memory continuously and triggers an emergency stop if the car enters an unsafe state - for example, doors opening while the car is moving. Written to MISRA C guidelines.
