#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>     
#include <sys/mman.h>  
#include <sys/stat.h>  
#include <unistd.h>    
#include <pthread.h>
#include "car_shared_mem.h"

// function Prototypes

void open_door(car_shared_mem *car);
void close_door(car_shared_mem *car);
void stop_elevator(car_shared_mem *car);
void service_on(car_shared_mem *car);
void service_off(car_shared_mem *car);
void move_up(car_shared_mem *car);
void move_down(car_shared_mem *car);
int updowncheck(car_shared_mem *car, const char *operation, const char *car_name);



int main(int argc, char *argv[]) {
    if(argc != 3) {
        fprintf(stderr, "%s : \nYou need to input car name and operation\n", argv[0]);
        return(EXIT_FAILURE);
    }
    // calling the shared memory the name of the car
    char share_mem_name[256]; 
    snprintf(share_mem_name, sizeof(share_mem_name), "/car%s", argv[1]);

    // opening shared memory
    int fd = shm_open(share_mem_name, O_RDWR, 0666);
    if (fd == -1) {
        fprintf(stderr, "Unable to access car %s.\n", argv[1]);
        return EXIT_FAILURE; 
    }

    // mapping the shared memory

    car_shared_mem *car = mmap(NULL, sizeof(car_shared_mem), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (car == MAP_FAILED) {
        perror("mmap");
        return EXIT_FAILURE;
    }
    
    // Decision maker - finds what the user input and calls the correct function 
    if (strcmp(argv[2], "open") == 0) {
            open_door(car);
        } else if (strcmp(argv[2], "close") == 0) {
            close_door(car);
        } else if (strcmp(argv[2], "stop") == 0) {
            stop_elevator(car);
        } else if (strcmp(argv[2], "service_on") == 0) {
            service_on(car);
        } else if (strcmp(argv[2], "service_off") == 0) {
            service_off(car);
        } else if (strcmp(argv[2], "up") == 0) {
            if(updowncheck(car, "up", argv[1]) == 0){
            move_up(car);
            }
        } else if (strcmp(argv[2], "down") == 0) {
            if(updowncheck(car, "down", argv[1]) == 0){
            move_down(car);
            }
        } else {
            fprintf(stderr, "Invalid operation.\n");
            return EXIT_FAILURE;
        }
return 0;
}


// defining functions

int updowncheck(car_shared_mem *car, const char *operation, const char *car_name) {
    // checking the other up and down possible errors
    if (car->individual_service_mode != 1) {
        fprintf(stderr, "Operation only allowed in service mode.\n");
        return -1;
    }
    // We don't want any movement when the doors are open now do we
    if(strcmp(car->status, "Open") == 0 || strcmp(car->status, "Opening") == 0 || strcmp(car->status, "Closing")== 0) {
    fprintf(stderr, "Operation not allowed while doors are open.\n");
            return -1;
    } 
    // Making them wait till the elevator stops before moving again
    if (strcmp(car->status, "Between") == 0) {
            fprintf(stderr, "Operation not allowed while elevator is moving.\n");
            return -1;
    }
    return 0;
}


// I don't want to write this every time: whenever we access a shared variable we mutex lock it first to prevent collisions
// pthread_cond_signal(&car->cond) is used to wake up the car thread before we relinquish the mutex

// Open the doors
void open_door(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);
    car->open_button = 1;
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// Close the doors
void close_door(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);
    car->close_button = 1;
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// Emergency stop
void stop_elevator(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);
    car->emergency_stop = 1;
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// Enable individual service mode
void service_on(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);
    car->individual_service_mode = 1;
    car->emergency_mode = 0;
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// Disable individual service mode
void service_off(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);
    car->individual_service_mode = 0;
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// move elevator up one level
void move_up(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);

    char next[16]; // big enough for our floor names and so the compiler can't complain
    int num = 0;

    // acounting for basement floors
    if (car->current_floor[0] == 'B') {
        sscanf(car->current_floor + 1, "%d", &num);
        if (num > 1)
            sprintf(next, "B%d", num - 1);
        else
            sprintf(next, "%d", 1); // above b1 is 1 
    } else {
        sscanf(car->current_floor, "%d", &num);
        // stop the car from going above the roof, in the industry we call this a willy wonka
        if (num < 999)
            sprintf(next, "%d", num + 1);
        else
            sprintf(next, "%d", num);
    }

    strcpy(car->destination_floor, next);
    pthread_cond_signal(&car->cond);
    pthread_mutex_unlock(&car->mutex);
}

// move elevator down one level
void move_down(car_shared_mem *car) {
    pthread_mutex_lock(&car->mutex);

    char next[16]; // again, enough storage so the compiler doesn't complain
    int num = 0;

    if (car->current_floor[0] == 'B') {
        // stopping the car from going through the floor 
        sscanf(car->current_floor + 1, "%d", &num);
        if (num < 99)
            sprintf(next, "B%d", num + 1);
        else
            strcpy(next, car->current_floor);
    } else {
        sscanf(car->current_floor, "%d", &num);
        if (num > 1)
            sprintf(next, "%d", num - 1);
        else
            sprintf(next, "B%d", 1); // down from 1 goes to B1
    }

    // saving the destination location so controller can see
    strcpy(car->destination_floor, next);
    // Waking up the other threads so they can react
    pthread_cond_signal(&car->cond);
    // We can safely release the mutex now
    pthread_mutex_unlock(&car->mutex);
}
