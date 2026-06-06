#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include <stdint.h>
#include "car_shared_mem.h"

/*
Safety Notes
- write() is used instead of printf() to remove the possibility of stdio causing buffering issues
  messages are sent immediately so they can't be trapped in a buffer in the event that process stops.

- The approach chosen for floor vallidation match that shown in the scenario description:
  There are normal floors: 1-999 and basement floor B1-B9
  
- Polling is avoided by using pthread_cond_wait() - it releases the thread's mutex puts the thread 
  to sleep until a wake condition is triggered - upon waking the mutex is regained.
  This all happens uninterrupted so nothing else can mess the sequence up
*/

// check that the status is one of the valid strings
static int valid_status(const char *status) {
    const char *ok[] = {"Open", "Opening", "Closing", "Closed", "Between"};
    for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
        if (strcmp(status, ok[i]) == 0)
            return 1;
    return 0;
}

// floor check - note only handles the scenario in the brief not very modular atm 
static int valid_floor(const char *floor) {
    if (floor == NULL || floor[0] == '\0' || strlen(floor) > 4)
        return 0;

    int num = 0;

    // Basement floors - "B" followed by 1-99
    if (floor[0] == 'B') {
        if (sscanf(floor, "B%d", &num) != 1)
            return 0;
        return (num >= 1 && num <= 99);
    }

    // Normal floors - 1 to 999
    if (sscanf(floor, "%d", &num) != 1)
        return 0;

    return (num >= 1 && num <= 999);
}

// confirm 0/1 fields aren't showing nonsense values
static int bool_field_invalid(const car_shared_mem *car) {
    if (car->open_button > 1) return 1;
    if (car->close_button > 1) return 1;
    if (car->safety_system > 1) return 1;
    if (car->door_obstruction > 1) return 1;
    if (car->overload > 1) return 1;
    if (car->emergency_stop > 1) return 1;
    if (car->individual_service_mode > 1) return 1;
    if (car->emergency_mode > 1) return 1;
    return 0;
}

// function to safely print to terminal
static void note(const char *msg) {
    write(STDOUT_FILENO, msg, strlen(msg));
}

int main(int argc, char *argv[]) {
    // we expect exactly one argument: the car's name
    if (argc != 2) {
        const char usage[] = "Usage: ./safety {car name}\n";
        write(STDERR_FILENO, usage, sizeof(usage) - 1);
        return EXIT_FAILURE;
    }

    // build the shared memory name, e.g. /carA when argv[1] is A
    char mem_name[256];
    snprintf(mem_name, sizeof(mem_name), "/car%s", argv[1]);

    // try opening the shared memory segment for this car
    int fd = shm_open(mem_name, O_RDWR, 0666);
    if (fd == -1) {
        // if it's not there, tell the operator and bail out
        char msg[300];
        snprintf(msg, sizeof(msg), "Unable to access car %s.\n", argv[1]);
        note(msg);
        return EXIT_FAILURE;
    }

    // map the shared memory so we can actually read/write the car’s data
    car_shared_mem *car = mmap(NULL, sizeof(car_shared_mem), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (car == MAP_FAILED) {
        const char err[] = "mmap failed\n"; // this would be rare, but we’ll handle it
        write(STDERR_FILENO, err, sizeof(err) - 1);
        return EXIT_FAILURE;
    }

    // continuous monitoring loop
    for (;;) {
        pthread_mutex_lock(&car->mutex);
        pthread_cond_wait(&car->cond, &car->mutex);

        // keep safety system active
        if (car->safety_system != 1)
            car->safety_system = 1;

        /// obstruction while closing → open doors again
        if (car->door_obstruction == 1 && strcmp(car->status, "Closing") == 0) {
            strcpy(car->status, "Opening");
        }

        // overload triggered
        if (car->overload == 1 && car->emergency_mode == 0) {
            note("The overload sensor has been tripped!\n");
            car->emergency_mode = 1;
        }
        // emergency stop triggered
                if (car->emergency_stop == 1 && car->emergency_mode == 0) {
                    note("The emergency stop button has been pressed!\n");
                    car->emergency_mode = 1;
                    car->emergency_stop = 0;
                }
        // data consistency check (only if we aren't in emergency mode already)
        if (car->emergency_mode != 1) {
            int bad = 0;
            // listing out all the reasons we might want to flip on emergency mode
            if (!valid_floor(car->current_floor)) bad = 1;
            if (!valid_floor(car->destination_floor)) bad = 1;
            if (!valid_status(car->status)) bad = 1;
            if (bool_field_invalid(car)) bad = 1;

            // if obstruction is set, status must be Opening or Closing
            if (car->door_obstruction == 1 &&
                strcmp(car->status, "Opening") != 0 &&
                strcmp(car->status, "Closing") != 0)
                bad = 1;

            if (bad) {
                note("Data consistency error!\n");
                car->emergency_mode = 1; // activating emergency mode
            }
        }

        pthread_mutex_unlock(&car->mutex);
    }

    return 0;
}
