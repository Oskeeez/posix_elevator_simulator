#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "car_shared_mem.h"

// state machine to handle everythign the doors can do 
typedef enum { DOOR_IDLE, DOOR_OPENING, DOOR_OPEN, DOOR_CLOSING } door_state;

static car_shared_mem *shared = NULL; // adress of shared memory
static int shm_fd = -1; // initialising with zero cause its not open yet
static char shm_name[64];  // spot to store the shared memory name        

// Core car variables and range limits
static int delay_ms = 0; // how long to wait between floor updates (simulated travel time)
static int min_floor = 0; // lowest floor the car can reach
static int max_floor = 0; // highest floor the car can reach

static volatile sig_atomic_t shutting_down = 0; // set when SIGINT is caught so we can exit cleanly

// Connection to controller
static pthread_mutex_t ctrl_lock = PTHREAD_MUTEX_INITIALIZER; // protects access to controller socket
static int ctrl_fd = -1; // file descriptor for controller connection
static int ctrl_listener_running = 0; // nonzero when controller listener thread is active
static long long next_connect_at = 0; // next time to retry connecting if link is down

static char car_name[32]; // name of this car (e.g. "Alpha")
static char low_floor[8]; // string form of car’s minimum floor
static char high_floor[8]; // string form of car’s maximum floor

// Local operating state
static door_state door = DOOR_IDLE; // current door state (opening, closing, idle)
static long long door_due = -1; // timestamp when door should next change state
static int door_auto_close = 1; // if true, doors close automatically after a delay

static int move_dir = 0; // +1 going up, -1 going down, 0 stopped
static long long move_due = -1; // time when current movement finishes

static int service_announced = 0; // flag so "individual service" is only sent once
static int emergency_announced = 0; // flag so "emergency" message is only sent once
static int disconnect_after_emergency = 0; // if true, disconnects after emergency sequence ends

static int safety_ready = 0; // set when safety checks are passed and car can operate
static long long last_heartbeat = 0; // last time we heard from the controller
static long long heartbeat_timeout = 0; // how long we wait before deciding connection is dead

// Data to publish back to the controller
static pthread_mutex_t publish_lock = PTHREAD_MUTEX_INITIALIZER; // protects publish data from races
static int publish_dirty = 0; // flips when new info is ready for the controller
static char publish_status[8]; // text form of state ("Open", "Moving", etc.)
static char publish_current[4]; // current floor string
static char publish_destination[4]; // next destination floor string


// Helper functions

// monotonic clock in ms, making sure we're accurate even if system time changes or sleeps
static long long now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000LL + ts.tv_nsec / 1000000LL;
}

// sleep for a given number of milliseconds
static void sleep_ms(int ms) {
    struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

// convert floor string to integer value (handles basement floors)
static int floor_value(const char *f) {
    if (f[0] == 'B' || f[0] == 'b') return -atoi(f + 1);
    return atoi(f);
}

// turn a numeric floor back into a string like "B2" or "5"
static void format_floor(int value, char *buf, size_t len) {
    if (value < 0) snprintf(buf, len, "B%d", -value);
    else snprintf(buf, len, "%d", value);
}

// keep destination floor within valid range, signal threads if it changes
static void clamp_destination_locked(void) {
    int dest = floor_value(shared->destination_floor);
    if (dest < min_floor) dest = min_floor;
    if (dest > max_floor) dest = max_floor;

    char buf[4];
    format_floor(dest, buf, sizeof(buf));

    // if clamped value differs, update and wake up any waiting threads
    if (strcmp(shared->destination_floor, buf) != 0) {
        strncpy(shared->destination_floor, buf, sizeof(shared->destination_floor) - 1);
        shared->destination_floor[sizeof(shared->destination_floor) - 1] = '\0';
        pthread_cond_broadcast(&shared->cond);
    }
}


// copy current shared state into publish buffer so controller can read it
static void mark_publish_locked(void) {
    pthread_mutex_lock(&publish_lock);
    strncpy(publish_status, shared->status, sizeof(publish_status) - 1);
    publish_status[sizeof(publish_status) - 1] = '\0';
    strncpy(publish_current, shared->current_floor, sizeof(publish_current) - 1);
    publish_current[sizeof(publish_current) - 1] = '\0';
    strncpy(publish_destination, shared->destination_floor, sizeof(publish_destination) - 1);
    publish_destination[sizeof(publish_destination) - 1] = '\0';
    publish_dirty = 1; // flag that new data is ready to be published
    pthread_mutex_unlock(&publish_lock);
}

// update shared status string if it’s changed, then signal anyone waiting
static void set_status_locked(const char *s) {
    if (strcmp(shared->status, s) != 0) {
        strncpy(shared->status, s, sizeof(shared->status) - 1);
        shared->status[sizeof(shared->status) - 1] = '\0';
        pthread_cond_broadcast(&shared->cond); // wake up threads waiting for status changes
        mark_publish_locked(); // refresh publish buffer with new status
    }
}

// simple wrapper for clarity – keeps naming consistent with other setters
static void set_state_locked(const char *status) {
    set_status_locked(status);
}

// update current floor if it’s changed, then notify waiting threads
static void set_current_floor_locked(int value) {
    char buf[4];
    format_floor(value, buf, sizeof(buf));
    if (strcmp(shared->current_floor, buf) != 0) {
        strncpy(shared->current_floor, buf, sizeof(shared->current_floor) - 1);
        shared->current_floor[sizeof(shared->current_floor) - 1] = '\0';
        pthread_cond_broadcast(&shared->cond); // signal anyone monitoring floor changes
        mark_publish_locked(); // update what the controller sees
    }
}

// update destination floor and trigger any waiting updates
static void set_destination_floor_locked(int value) {
    char buf[4];
    format_floor(value, buf, sizeof(buf));
    if (strcmp(shared->destination_floor, buf) != 0) {
        strncpy(shared->destination_floor, buf, sizeof(shared->destination_floor) - 1);
        shared->destination_floor[sizeof(shared->destination_floor) - 1] = '\0';
        pthread_cond_broadcast(&shared->cond); // let other threads know destination changed
        mark_publish_locked(); // refresh publish buffer with new destination
    }
}


// controller communication

// write entire buffer to socket, retry if interrupted
static int write_full(int fd, const void *buf, size_t len) {
    const unsigned char *p = buf;
    size_t left = len;
    while (left > 0) {
        ssize_t n = write(fd, p, left);
        if (n < 0) {
            if (errno == EINTR) continue; // try again if system call interrupted
            return -1;
        }
        p += (size_t)n;
        left -= (size_t)n;
    }
    return 0;
}

// read exact number of bytes, handles partial reads and interruptions
static int read_full(int fd, void *buf, size_t len) {
    unsigned char *p = buf;
    size_t left = len;
    while (left > 0) {
        ssize_t n = read(fd, p, left);
        if (n == 0) return 0; // socket closed
        if (n < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        p += (size_t)n;
        left -= (size_t)n;
    }
    return 1;
}

// send a framed message (2-byte length prefix + message)
static int send_message16(int fd, const char *msg) {
    uint16_t len = (uint16_t)strlen(msg);
    uint16_t net = htons(len);
    if (write_full(fd, &net, sizeof(net)) < 0) return -1;
    if (len && write_full(fd, msg, len) < 0) return -1;
    return 0;
}

// close controller connection safely and reset fd
static void disconnect_controller(void) {
    pthread_mutex_lock(&ctrl_lock);
    int fd = ctrl_fd;
    ctrl_fd = -1;
    pthread_mutex_unlock(&ctrl_lock);

    if (fd >= 0) {
        shutdown(fd, SHUT_RDWR);
        close(fd);
    }
}

// send a simple text message to controller if link is active
static void send_simple_message(const char *msg) {
    pthread_mutex_lock(&ctrl_lock);
    int fd = ctrl_fd;
    pthread_mutex_unlock(&ctrl_lock);
    if (fd < 0) return; // not connected
    if (send_message16(fd, msg) < 0) disconnect_controller(); // failed send, drop link
}

// send latest status update to controller when in normal mode
static void maybe_publish_status(void) {
    if (shared->individual_service_mode || shared->emergency_mode) return; // skip special modes

    pthread_mutex_lock(&publish_lock);
    if (!publish_dirty) {
        pthread_mutex_unlock(&publish_lock);
        return; // nothing new to send
    }

    char status[8], cur[4], dest[4];
    strcpy(status, publish_status);
    strcpy(cur, publish_current);
    strcpy(dest, publish_destination);
    publish_dirty = 0; // mark data as sent
    pthread_mutex_unlock(&publish_lock);

    pthread_mutex_lock(&ctrl_lock);
    int fd = ctrl_fd;
    pthread_mutex_unlock(&ctrl_lock);
    if (fd < 0) return;

    char line[64];
    snprintf(line, sizeof(line), "STATUS %s %s %s", status, cur, dest);
    if (send_message16(fd, line) < 0) disconnect_controller(); // drop controller if send fails
}


//controller told us to hit a floor; reuse existing state machine instead of new logic
static void handle_floor_command_locked(int target) {
    if (target < min_floor) target = min_floor;  // clamp the dest to min allowed
    if (target > max_floor) target = max_floor;  // clamp target to max allowed
    set_destination_floor_locked(target);  // update shared memory with destination

    int current = floor_value(shared->current_floor);  // get numeric current floor

    if (shared->individual_service_mode) {  // manual/service mode handled separately
        if (!move_dir && target != current && door == DOOR_IDLE && strcmp(shared->status, "Closed") == 0) {
            move_dir = (target > current) ? 1 : -1;  // decide direction
            move_due = now_ms() + delay_ms;  // schedule start of motion
            set_state_locked("Between");  // mark as travelling
        }
        return;  // skip normal logic
    }

    if (door != DOOR_IDLE) return;  // don’t do anything while doors are moving

    if (target == current) {  // already at target floor
        if (strcmp(shared->status, "Closed") == 0 || strcmp(shared->status, "Closing") == 0) {
            door = DOOR_OPENING;  // start opening
            door_due = now_ms() + delay_ms;  // set time for door to finish opening
            door_auto_close = 1;  // enable auto close
            set_state_locked("Opening");  // update shared state
        }
    } 
    else if (!move_dir && strcmp(shared->status, "Closed") == 0) {  // if idle and ready, start moving
        move_dir = (target > current) ? 1 : -1;  // choose direction
        move_due = now_ms() + delay_ms;  // schedule first movement tick
        set_state_locked("Between");  // set to travelling state
    }
}


// background thread that listens for messages from the controller (mostly FLOOR commands)
static void *controller_listener(void *arg) {
    int fd = *(int *)arg;  // controller socket passed in
    free(arg);

    for (;;) {
        uint16_t len_net;  
        int r = read_full(fd, &len_net, sizeof(len_net));  // read message length
        if (r <= 0) break;  // controller disconnected
        uint16_t len = ntohs(len_net);  // convert to host order
        char *msg = malloc(len + 1);
        if (!msg) break;  // out of memory, just exit
        if (len) {
            r = read_full(fd, msg, len);  // read message body
            if (r <= 0) {  // connection dropped mid-message
                free(msg);
                break;
            }
        }
        msg[len] = '\0';  // null terminate message

        if (strncmp(msg, "FLOOR ", 6) == 0) {  // controller requested a floor change
            char floor_str[8];
            if (sscanf(msg, "FLOOR %7s", floor_str) == 1) {
                pthread_mutex_lock(&shared->mutex);  // protect shared memory
                int value = floor_value(floor_str);  // turn floor text into number
                handle_floor_command_locked(value);  // reuse main floor handling logic
                pthread_mutex_unlock(&shared->mutex);
            }
        }
        free(msg);  // free buffer each loop
    }

    disconnect_controller();  // cleanly close socket when loop ends
    pthread_mutex_lock(&ctrl_lock);
    ctrl_listener_running = 0;  // mark listener as stopped
    pthread_mutex_unlock(&ctrl_lock);
    return NULL;
}

// attempts to connect or reconnect to controller occasionally (not constantly)
static void attempt_controller_connect(void) {
    if (!safety_ready || shared->individual_service_mode || shared->emergency_mode) return;  // skip if not safe or in special mode
    long long now = now_ms();
    if (now < next_connect_at) return;  // too soon to retry

    pthread_mutex_lock(&ctrl_lock);
    int already = ctrl_fd >= 0;  // already connected?
    pthread_mutex_unlock(&ctrl_lock);
    if (already) return;

    int fd = socket(AF_INET, SOCK_STREAM, 0); // create socket
    if (fd < 0) {
        next_connect_at = now + (delay_ms ? delay_ms : 100); // try again later
        return;
    }

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(3000);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr); // localhost

    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) { // connection failed
        close(fd);
        next_connect_at = now + (delay_ms ? delay_ms : 100);
        return;
    }

    char reg[64];
    snprintf(reg, sizeof(reg), "CAR %s %s %s", car_name, low_floor, high_floor);  // register this car
    if (send_message16(fd, reg) < 0) {  // registration failed
        shutdown(fd, SHUT_RDWR);
        close(fd);
        next_connect_at = now + (delay_ms ? delay_ms : 100);
        return;
    }

    pthread_mutex_lock(&ctrl_lock);
    ctrl_fd = fd;  // store connection handle
    ctrl_listener_running = 1;
    pthread_mutex_unlock(&ctrl_lock);

    pthread_mutex_lock(&publish_lock);
    publish_dirty = 1;  // mark new data ready
    pthread_mutex_unlock(&publish_lock);
    maybe_publish_status();  // send initial status to controller

    int *arg = malloc(sizeof(int));
    if (!arg) {  // couldn't allocate listener arg
        disconnect_controller();
    } else {
        *arg = fd;
        pthread_t tid;
        if (pthread_create(&tid, NULL, controller_listener, arg) == 0) {  // start listener thread
            pthread_detach(tid);
        } else {  // failed to start listener
            free(arg);
            disconnect_controller();
        }
    }

    next_connect_at = now + (delay_ms ? delay_ms : 100);  // schedule next possible attempt
}


// core behaviour

// starts moving if idle and doors are fully closed
static void start_move_if_idle_locked(void) {
    if (move_dir || door != DOOR_IDLE) return; // ignore if already moving or door not idle
    if (strcmp(shared->status, "Closed") != 0) return; // only move once doors are closed

    int current = floor_value(shared->current_floor); // get current floor number
    int dest = floor_value(shared->destination_floor); // get destination floor number
    if (dest == current) return; // nothing to do if already there

    move_dir = (dest > current) ? 1 : -1; // set movement direction
    move_due = now_ms() + delay_ms; // schedule first movement event
    set_state_locked("Between"); // update status to "moving"
}

// handles timed movement from one floor to another
static void process_move_locked(void) {
    if (!move_dir) return; // not moving
    long long now = now_ms();
    if (move_due < 0 || now < move_due) return; // movement not yet due

    int current = floor_value(shared->current_floor) + move_dir; // move by one floor
    if (current < min_floor) current = min_floor; // clamp to min
    if (current > max_floor) current = max_floor; // clamp to max
    set_current_floor_locked(current); // update shared memory with new floor

    int dest = floor_value(shared->destination_floor);
    if (dest == current) { // reached destination
        move_dir = 0;
        move_due = -1;
        set_state_locked("Closed");
        if (!shared->individual_service_mode) { // in normal mode, open doors
            door = DOOR_OPENING;
            door_auto_close = 1;
            door_due = now + delay_ms;
            set_state_locked("Opening");
        }
    } else { // still en route
        move_due = now + delay_ms;
        set_state_locked("Between");
    }
}

// processes automatic door state changes
static void process_door_locked(void) {
    if (door == DOOR_IDLE) return; // nothing happening
    long long now = now_ms();
    if (door_due < 0 || now < door_due) return; // too early for next door action

    switch (door) {
        case DOOR_OPENING:
            door = DOOR_OPEN; // fully opened
            set_state_locked("Open");
            if (door_auto_close) { // schedule close if needed
                door_due = now + delay_ms;
            } else { // manual close only
                door = DOOR_IDLE;
                door_due = -1;
            }
            break;

        case DOOR_OPEN:
            door = DOOR_CLOSING; // start closing cycle
            door_due = now + delay_ms;
            set_state_locked("Closing");
            break;

        case DOOR_CLOSING:
            door = DOOR_IDLE; // door fully closed
            door_due = -1;
            set_state_locked("Closed");
            start_move_if_idle_locked(); // start next movement if needed
            break;

        default:
            door = DOOR_IDLE; // safety fallback
            door_due = -1;
            break;
    }
}

// responds to open button press, optionally staying open in service mode
static void handle_open_button_locked(int service_mode) {
    if (!shared->open_button) return; // button not pressed
    shared->open_button = 0; // reset flag
    pthread_cond_broadcast(&shared->cond); // notify other threads

    if (shared->emergency_mode) return; // ignore in emergency mode

    if (strcmp(shared->status, "Closed") == 0 || strcmp(shared->status, "Closing") == 0) {
        door = DOOR_OPENING;
        door_auto_close = service_mode ? 0 : 1; // disable auto close in service mode
        door_due = now_ms() + delay_ms;
        set_state_locked("Opening");
        move_dir = 0; // cancel any current movement
    }
}

// responds to close button press
static void handle_close_button_locked(void) {
    if (!shared->close_button) return; // button not pressed
    shared->close_button = 0;
    pthread_cond_broadcast(&shared->cond);

    if (strcmp(shared->status, "Open") == 0 || strcmp(shared->status, "Opening") == 0) {
        door = DOOR_CLOSING; // begin closing
        door_auto_close = 1;
        door_due = now_ms() + delay_ms;
        set_state_locked("Closing");
    }
}

// emergency triggered when heartbeat is lost
static void enter_emergency_locked(void) {
    shared->emergency_mode = 1; // mark emergency active
    pthread_cond_broadcast(&shared->cond);
    move_dir = 0; // stop movement
    door = DOOR_IDLE; // freeze door
    door_due = -1;
    set_state_locked("Closed");
    set_destination_floor_locked(floor_value(shared->current_floor)); // lock destination
    emergency_announced = 0;
    disconnect_after_emergency = 1;
}

// main control loop for car logic
static void main_loop(void) {
    while (!shutting_down) {
        long long loop_now = now_ms();
        int service_mode, emergency_mode;

        pthread_mutex_lock(&shared->mutex);

        clamp_destination_locked(); // ensure destination is valid
        service_mode = shared->individual_service_mode ? 1 : 0;
        emergency_mode = shared->emergency_mode ? 1 : 0;

        // safety system ready signal received
        if (shared->safety_system == 1) {
            shared->safety_system = 0;
            pthread_cond_broadcast(&shared->cond);
            safety_ready = 1;
            last_heartbeat = loop_now;
        }

        // check if heartbeat timed out then enter emergency mode 
        if (!emergency_mode && safety_ready && last_heartbeat > 0) {
            if (loop_now - last_heartbeat > heartbeat_timeout) {
                enter_emergency_locked();
                emergency_mode = 1;
            }
        }

        // service mode entry handling
        if (service_mode && !service_announced) {
            door_auto_close = 0;
            if (strcmp(shared->status, "Open") == 0) door = DOOR_IDLE;
            service_announced = 1;
        }

        // service mode exit handling
        if (!service_mode && service_announced) {
            service_announced = 0;
            next_connect_at = 0; // reconnect immediately
        }

        handle_open_button_locked(service_mode); // check manual open
        handle_close_button_locked(); // check manual close

        // normal operation if not in emergency
        if (!emergency_mode) {
            process_move_locked();
            process_door_locked();
            if (service_mode) start_move_if_idle_locked(); // allow movement in service
        }

        pthread_mutex_unlock(&shared->mutex);

        // handle communication messages for special modes
        if (service_mode && service_announced) {
            send_simple_message("INDIVIDUAL SERVICE");
            disconnect_controller();
        } else if (!service_mode && shared->emergency_mode && !emergency_announced) {
            send_simple_message("EMERGENCY");
            emergency_announced = 1;
            if (disconnect_after_emergency) {
                disconnect_controller();
                disconnect_after_emergency = 0;
            }
        }

        attempt_controller_connect(); // reconnect if link dropped
        maybe_publish_status(); // send current state to controller
        sleep_ms(1); // preventing the loop from hogging resources
    }
}


// setup / teardown

static void cleanup(void) {
    disconnect_controller(); // close controller connection if open
    if (shared) { // unmap shared memory
        munmap(shared, sizeof(*shared));
        shared = NULL;
    }
    if (shm_fd >= 0) { // close shared memory file descriptor
        close(shm_fd);
        shm_fd = -1;
    }
    if (shm_name[0]) shm_unlink(shm_name); // remove shared memory object
}

static void sig_handler(int sig) {
    (void)sig; // unused parameter
    shutting_down = 1; // signal main loop to exit cleanly
}

int main(int argc, char *argv[]) {
    if (argc != 5) { // require correct number of args
        fprintf(stderr, "Usage: %s {name} {lowest floor} {highest floor} {delay}\n", argv[0]);
        return EXIT_FAILURE;
    }

    strncpy(car_name, argv[1], sizeof(car_name) - 1); // copy car name
    car_name[sizeof(car_name) - 1] = '\0';
    strncpy(low_floor, argv[2], sizeof(low_floor) - 1); // copy lowest floor
    low_floor[sizeof(low_floor) - 1] = '\0';
    strncpy(high_floor, argv[3], sizeof(high_floor) - 1); // copy highest floor
    high_floor[sizeof(high_floor) - 1] = '\0';
    delay_ms = atoi(argv[4]); // travel time between floors
    if (delay_ms < 0) delay_ms = 0;

    min_floor = floor_value(low_floor); // numeric range setup
    max_floor = floor_value(high_floor);
    if (min_floor > max_floor) { // swap if reversed
        int tmp = min_floor;
        min_floor = max_floor;
        max_floor = tmp;
    }

    heartbeat_timeout = delay_ms * 3; // watchdog timeout
    if (heartbeat_timeout < 100) heartbeat_timeout = 100; // minimum threshold

    snprintf(shm_name, sizeof(shm_name), "/car%s", car_name); // unique shared memory name
    shm_fd = shm_open(shm_name, O_CREAT | O_RDWR, 0666);
    if (shm_fd == -1) { perror("shm_open"); return EXIT_FAILURE; }
    if (ftruncate(shm_fd, sizeof(*shared)) == -1) { perror("ftruncate"); return EXIT_FAILURE; }

    shared = mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
    if (shared == MAP_FAILED) { perror("mmap"); return EXIT_FAILURE; }

    memset(shared, 0, sizeof(*shared)); // clear shared memory contents

    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setpshared(&ma, PTHREAD_PROCESS_SHARED); // allow mutex across processes
    pthread_mutex_init(&shared->mutex, &ma);
    pthread_mutexattr_destroy(&ma);

    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setpshared(&ca, PTHREAD_PROCESS_SHARED); // allow condition variable sharing
    pthread_cond_init(&shared->cond, &ca);
    pthread_condattr_destroy(&ca);

    pthread_mutex_lock(&shared->mutex);
    strncpy(shared->current_floor, low_floor, sizeof(shared->current_floor) - 1); // start at lowest floor
    shared->destination_floor[0] = '\0'; // clear destination
    set_destination_floor_locked(min_floor); // ensure in valid range
    set_state_locked("Closed"); // initial door state
    pthread_mutex_unlock(&shared->mutex);

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = sig_handler; // handle SIGINT and SIGTERM for clean shutdown
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN); // ignore broken pipes from controller disconnects

    main_loop(); // enter main control loop
    cleanup(); // cleanup before exit
    return 0;
}

