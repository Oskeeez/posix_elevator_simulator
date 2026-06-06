/*
    Control design for scheduling multiple cars
    When there  are multiple cars availbale to handle the request the controller just picks the first
    one in the list that can reach both floors. 

    I went with this because I had trouble managing the logic required to implement more optimised 
    solutions and also due to time constraints. In future iterations I would decide to minimise wait time.

    If the queue for a car changes and the next floor at the front of the queue doesn’t match its current destination,
    the controller immediately sends a new FLOOR message so the car can adjust its path right away. 
    When the car reaches the floor at the head of its queue and starts opening its doors, that floor is
    removed and the next one is sent to the car. This kept everything responsive and helped pass the assignment test.
*/

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <signal.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <stdint.h>
#include <errno.h>
#include <pthread.h>

#define PORT 3000
#define MAX_CARS 10

// Each car keeps its own connection info, name, floor limits,
// queue of stops, and what direction it’s currently moving in.
typedef struct {
    int socket;
    char name[32];
    char min_floor[8];
    char max_floor[8];
    int active;
    char status[16], current[8], dest[8];
    char queue[16][8];
    int q_len;
    int direction; // +1 = going up, -1 = going down, 0 = idle
    int split;     // number of stops in the current direction segment
} Car;

static Car cars[MAX_CARS];
static int server_fd;
static pthread_mutex_t cars_lock = PTHREAD_MUTEX_INITIALIZER;

// Write exactl 'len' bytes to a socket, and retries if it gets interrupted.
static void write_full(int fd, const void *buf, size_t len) {
    const unsigned char *p = buf;
    while (len > 0) {
        ssize_t n = write(fd, p, len);
        if (n < 0) {
            if (errno == EINTR) continue;  // write again if a signal interrupted us
            perror("write");
            exit(1);
        }
        p += n;
        len -= (size_t)n;
    }
}

// Read exactly 'len' bytes from a socket, blocking until we have it all.
// Returns 0 if connection closed, 1 if success.
static int read_full(int fd, void *buf, size_t len) {
    unsigned char *p = buf;
    while (len > 0) {
        ssize_t n = read(fd, p, len);
        if (n == 0) return 0; // EOF — car disconnected
        if (n < 0) {
            if (errno == EINTR) continue; // try again on interrupt
            perror("read");
            exit(1);
        }
        p += n;
        len -= (size_t)n;
    }
    return 1;
}

// Send a message with a 16-bit length prefix so the receiver knows how much to read.
static void send_message16(int fd, const char *msg) {
    uint16_t n = htons((uint16_t)strlen(msg)); // convert to network byte order
    write_full(fd, &n, 2);
    write_full(fd, msg, strlen(msg));
}

// Read a framed message: first 2 bytes tell us the length, then we read the body.
// Returns a malloc’d string — caller frees it.
static char *receive_message16(int fd) {
    uint16_t n;
    if (!read_full(fd, &n, 2)) return NULL; // failed or closed
    uint16_t len = ntohs(n);
    char *buf = malloc(len + 1);
    if (!buf) { perror("malloc"); exit(1); }
    if (len && !read_full(fd, buf, len)) { free(buf); return NULL; }
    buf[len] = '\0';
    return buf;
}

// Converts a floor label like "B2" into an integer so we can compare easily.
// Basements are stored as negative numbers.
static int floor_value(const char *f) {
    return (f[0] == 'B') ? -atoi(f + 1) : atoi(f);
}

// Check if this car can travel between two given floors.
// It must be active and both floors must fall within its min and max.
static int car_can_service(const Car *c, const char *s, const char *d) {
    int min = floor_value(c->min_floor), max = floor_value(c->max_floor);
    int S = floor_value(s), D = floor_value(d);
    return c->active && S >= min && S <= max && D >= min && D <= max;
}

// Look through all cars and return the first one that can handle the job.
static Car *choose_car(const char *s, const char *d) {
    for (int i = 0; i < MAX_CARS; i++)
        if (car_can_service(&cars[i], s, d))
            return &cars[i];
    return NULL;
}

// Find which car this socket belongs to.
static int car_index_by_socket(int s) {
    for (int i = 0; i < MAX_CARS; i++)
        if (cars[i].active && cars[i].socket == s)
            return i;
    return -1;
}

// Remove a car when it disconnects.
static void unregister_car_by_index(int i) {
    if (i < 0 || i >= MAX_CARS || !cars[i].active) return;
    close(cars[i].socket);
    memset(&cars[i], 0, sizeof(cars[i]));
}

// Register a new car — set up its name, range, and initial state.
static int register_car_locked(int s, const char *n, const char *lo, const char *hi) {
    for (int i = 0; i < MAX_CARS; i++)
        if (!cars[i].active) {
            memset(&cars[i], 0, sizeof(cars[i]));
            cars[i].socket = s;
            strncpy(cars[i].name, n, sizeof(cars[i].name) - 1);
            strncpy(cars[i].min_floor, lo, sizeof(cars[i].min_floor) - 1);
            strncpy(cars[i].max_floor, hi, sizeof(cars[i].max_floor) - 1);
            cars[i].active = 1;
            strcpy(cars[i].status, "Closed");
            strncpy(cars[i].current, lo, sizeof(cars[i].current) - 1);
            strncpy(cars[i].dest, lo, sizeof(cars[i].dest) - 1);
            return i;
        }
    return -1;
}

// Check if a floor already exists in the queue.
static int queue_contains(const Car *c, const char *f) {
    for (int i = 0; i < c->q_len; i++)
        if (strcmp(c->queue[i], f) == 0)
            return 1;
    return 0;
}

// Pop the top floor off the queue after it’s served.
static void queue_pop(Car *c) {
    if (c->q_len <= 0) return;
    for (int i = 1; i < c->q_len; i++)
        strcpy(c->queue[i - 1], c->queue[i]);
    c->q_len--;
}

// Peek at the next floor the car’s heading to, without removing it.
static const char *queue_front(const Car *c) {
    return (c->q_len > 0) ? c->queue[0] : NULL;
}

// Send a FLOOR command telling the car which floor to move toward.
static void send_floor_cmd(Car *c, const char *f) {
    if (!c || !c->active) return;
    char line[32];
    snprintf(line, sizeof(line), "FLOOR %s", f);
    send_message16(c->socket, line);
}

// Simple sign function: returns +1, 0, or -1.
static int signum(int v) { 
    return (v > 0) - (v < 0); // clever little trick using boolean math
}

// Figure out where the “split” point is between the upward and downward queue segments.
static int compute_split(const Car *c) {
    // if the car isn’t moving or has no queue, nothing to split
    if (c->direction == 0 || c->q_len <= 0) return 0;

    int split = c->q_len; // assume everything’s in one segment to start

    // look through queue to find where the order flips (up vs down)
    for (int i = 1; i < c->q_len; ++i) {
        int prev = floor_value(c->queue[i - 1]);
        int curr = floor_value(c->queue[i]);

        if (c->direction > 0) { // going up
            if (curr < prev) { // if it suddenly drops, we’ve hit the split
                split = i;
                break;
            }
        } else { // going down
            if (curr > prev) { // same logic but reversed
                split = i;
                break;
            }
        }
    }

    // if no change found, split covers the whole list
    if (split == 0) split = c->q_len;
    return split;
}

// Adds a new stop into the car’s queue in the right position.
static void insert_stop(Car *c, const char *f, int seg_dir, int cur_val) {
    // don’t insert if queue is full or that floor is already in there
    if (c->q_len >= 16 || queue_contains(c, f)) return;

    // figure out direction if not given yet
    if (seg_dir == 0)
        seg_dir = (floor_value(f) >= cur_val) ? +1 : -1;

    // if this is the first stop ever, set the car’s direction
    if (c->direction == 0 && c->q_len == 0) {
        c->direction = seg_dir;
        c->split = 0;
    }

    int start, end;
    // choose whether we’re inserting into the current direction group or the other one
    if (c->direction == 0 || seg_dir == c->direction) {
        start = 0;
        end = c->split;
    } else {
        start = c->split;
        end = c->q_len;
    }

    int pos = end; // default insert at end of chosen segment

    if (seg_dir == +1) { // for upward movement, keep sorted low → high
        for (int i = start; i < end; ++i) {
            if (floor_value(c->queue[i]) > floor_value(f)) {
                pos = i;
                break;
            }
        }
    } else { // for downward movement, sorted high → low
        for (int i = start; i < end; ++i) {
            if (floor_value(c->queue[i]) < floor_value(f)) {
                pos = i;
                break;
            }
        }
    }

    // move everything after pos one step forward to make room
    for (int i = c->q_len; i > pos; --i)
        strcpy(c->queue[i], c->queue[i - 1]);

    // copy the new stop into position
    strncpy(c->queue[pos], f, sizeof(c->queue[pos]) - 1);
    c->queue[pos][sizeof(c->queue[pos]) - 1] = '\0';
    c->q_len++;

    // update direction info — if this fits in main segment, adjust split count
    if (c->direction == 0 || seg_dir == c->direction) {
        c->split++;
        if (c->direction == 0) c->direction = seg_dir;
    }
}

// Makes sure the car’s direction is valid and points where it needs to go.
static void ensure_direction(Car *c, int cur_val) {
    // no queue means no direction
    if (c->q_len == 0) {
        c->direction = 0;
        c->split = 0;
        return;
    }

    // only recalc if direction is missing or split is zero
    if (c->split == 0 || c->direction == 0) {
        int dir = 0;

        // look for the first floor that’s different from current
        for (int i = 0; i < c->q_len; ++i) {
            int v = floor_value(c->queue[i]);
            dir = signum(v - cur_val);
            if (dir != 0) break; // stop once we find any direction
        }

        // default to going up if still can’t tell
        if (dir == 0) dir = +1;

        c->direction = dir;
        c->split = compute_split(c); // re-evaluate split for this new direction
    }
}


// Adds both a pickup and dropoff into the queue for a single call.
static void enqueue_call(Car *c, const char *src, const char *dst) {
    int cur_val = floor_value(c->current);  // current floor value of the car
    int src_val = floor_value(src);         // numeric form of pickup floor
    int dst_val = floor_value(dst);         // numeric form of destination floor
    int call_dir = signum(dst_val - src_val); // direction of travel for this call
    int seg_dir = (call_dir >= 0) ? +1 : -1;  // choose segment direction (+1 up, -1 down)

    // if the car is idle (no queue), reset its direction info
    if (c->q_len == 0) {
        c->direction = 0;
        c->split = 0;
    }

    // add the pickup first, then the destination into the queue
    insert_stop(c, src, seg_dir, cur_val);
    insert_stop(c, dst, seg_dir, cur_val);

    // recheck that the direction and split are valid after changes
    ensure_direction(c, cur_val);
}

// Each car runs in its own thread so the controller can talk to all cars in parallel.
static void *car_thread(void *arg) {
    int s = *(int*)arg;   // grab socket fd passed to the thread
    free(arg);            // free dynamically allocated pointer

    for (;;) {
        char *m = receive_message16(s);  // read message from the car
        if (!m) break;                   // stop loop if connection closed

        // handle STATUS updates like “STATUS Opening 6 8”
        if (strncmp(m, "STATUS ", 7) == 0) {
            char st[16], cur[8], dst[8];
            // break message into status, current floor, and destination floor
            if (sscanf(m, "STATUS %15s %7s %7s", st, cur, dst) == 3) {
                pthread_mutex_lock(&cars_lock);
                int i = car_index_by_socket(s); // find which car sent this
                if (i >= 0) {
                    // update car's live info
                    strcpy(cars[i].status, st);
                    strcpy(cars[i].current, cur);
                    strcpy(cars[i].dest, dst);

                    int cur_floor = floor_value(cur);
                    const char *front = queue_front(&cars[i]); // get current target floor

                    // when a car reports "Opening" on its target floor, mark that stop as complete
                    if (front && strcmp(front, cur) == 0 && strcmp(st, "Opening") == 0) {
                        queue_pop(&cars[i]);             // remove completed stop
                        if (cars[i].split > 0) cars[i].split--;

                        // if nothing left to do, reset to idle
                        if (cars[i].q_len == 0) {
                            cars[i].split = 0;
                            cars[i].direction = 0;
                        } else {
                            // if we’ve finished one segment, flip direction
                            if (cars[i].split == 0) {
                                if (cars[i].direction != 0)
                                    cars[i].direction = -cars[i].direction;

                                // recalculate queue split for the new direction
                                cars[i].split = compute_split(&cars[i]);

                                // if still nothing makes sense, re-derive direction manually
                                if (cars[i].split == 0)
                                    ensure_direction(&cars[i], cur_floor);
                            }
                        }

                        // tell the car its next floor if any remain
                        const char *next = queue_front(&cars[i]);
                        if (next) send_floor_cmd(&cars[i], next);
                    }
                }
                pthread_mutex_unlock(&cars_lock);
            }
        }

        // handle disconnection or mode changes
        else if (strcmp(m, "INDIVIDUAL SERVICE") == 0 ||
                 strcmp(m, "EMERGENCY") == 0) {
            free(m);
            break; // end this thread for the car
        }

        free(m); // free message buffer each loop
    }

    // cleanup when a car disconnects
    pthread_mutex_lock(&cars_lock);
    int idx = car_index_by_socket(s);
    unregister_car_by_index(idx);
    pthread_mutex_unlock(&cars_lock);
    return NULL;
}


// Handles Ctrl+C or SIGINT to shut everything down cleanly.
static void handle_sigint(int s) {
    (void)s;
    printf("Shutting down controller...\n");
    pthread_mutex_lock(&cars_lock);
    for (int i = 0; i < MAX_CARS; i++)
        if (cars[i].active)
            close(cars[i].socket);
    pthread_mutex_unlock(&cars_lock);
    close(server_fd);
    exit(0);
}

// Main controller loop — listens for both cars and call panels.
int main(void) {
    struct sockaddr_in a, c;
    socklen_t l = sizeof(c);
    int opt = 1;
    memset(cars, 0, sizeof(cars)); // clear all car data at startup

    signal(SIGPIPE, SIG_IGN);      // ignore broken pipe errors if a socket closes
    signal(SIGINT, handle_sigint); // allow clean shutdown with Ctrl+C

    server_fd = socket(AF_INET, SOCK_STREAM, 0); // create the main TCP socket
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)); // allow quick restarts

    a.sin_family = AF_INET;           // IPv4
    a.sin_addr.s_addr = INADDR_ANY;   // accept connections on any interface
    a.sin_port = htons(PORT);         // listen on our defined port

    // Bind to the port so others can connect
    if (bind(server_fd, (struct sockaddr*)&a, sizeof(a)) < 0) { perror("bind"); return 1; }

    // Start listening for incoming TCP connections
    if (listen(server_fd, 5) < 0) { perror("listen"); return 1; }

    printf("Controller running. Listening on port %d...\n", PORT);

    // Accept connections in a loop — never exits unless interrupted
    while (1) {
        int fd = accept(server_fd, (struct sockaddr*)&c, &l); // wait for a connection
        if (fd < 0) continue; // ignore failed accepts

        char *m = receive_message16(fd); // first message tells us who’s connecting
        if (!m) { close(fd); continue; } // if nothing received, close it

        // If it’s a CALL message (from a call panel)
        if (strncmp(m, "CALL", 4) == 0) {
            char s1[8], s2[8];
            if (sscanf(m, "CALL %7s %7s", s1, s2) == 2) {
                pthread_mutex_lock(&cars_lock);
                Car *ch = choose_car(s1, s2); // pick a car that can do the trip

                if (ch) {
                    char r[64];
                    snprintf(r, sizeof(r), "CAR %s", ch->name); // tell panel which car took the job
                    send_message16(fd, r);

                    int was_empty = (ch->q_len == 0); // note if the car was idle
                    enqueue_call(ch, s1, s2);         // queue both pickup and dropoff

                    // if the car was idle, tell it to move right away
                    if (was_empty) {
                        const char *front = queue_front(ch);
                        if (front) send_floor_cmd(ch, front);
                    }
                } else {
                    send_message16(fd, "UNAVAILABLE"); // no car could take it
                }

                pthread_mutex_unlock(&cars_lock);
            }

            // calls are one-shot connections, close when done
            free(m);
            shutdown(fd, SHUT_RDWR);
            close(fd);
        }

        // If it’s a CAR message (car registering itself)
        else if (strncmp(m, "CAR", 3) == 0) {
            char n[32], lo[8], hi[8];
            if (sscanf(m, "CAR %31s %7s %7s", n, lo, hi) == 3) {
                pthread_mutex_lock(&cars_lock);
                int idx = register_car_locked(fd, n, lo, hi); // add this car to our list
                pthread_mutex_unlock(&cars_lock);

                if (idx >= 0) {
                    free(m);
                    pthread_t t;
                    int *arg = malloc(sizeof(int)); // pass socket fd to thread
                    *arg = fd;
                    pthread_create(&t, NULL, car_thread, arg); // launch a handler thread for this car
                    pthread_detach(t); // we don’t need to join it later
                } else {
                    // too many cars connected already
                    free(m);
                    shutdown(fd, SHUT_RDWR);
                    close(fd);
                }
            } else {
                // bad registration format
                free(m);
                shutdown(fd, SHUT_RDWR);
                close(fd);
            }
        }

        // Anything else we don’t recognize — close connection
        else {
            free(m);
            shutdown(fd, SHUT_RDWR);
            close(fd);
        }
    }
}

