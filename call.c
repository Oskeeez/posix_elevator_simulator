#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <stdint.h>
#include <errno.h>

#define CONTROLLER_PORT 3000 // controller listens on this port

// 16-bit length-prefixed I/O helpers

static void write_full(int fd, const void *buf, size_t len) {
    const unsigned char *p = (const unsigned char*)buf;
    size_t left = len;
    while (left > 0) {
        ssize_t n = write(fd, p, left);
        if (n < 0) {
            if (errno == EINTR) continue; // retry if interrupted
            perror("write");
            exit(1);
        }
        p += n;
        left -= (size_t)n;
    }
}

static int read_full(int fd, void *buf, size_t len) {
    unsigned char *p = (unsigned char*)buf;
    size_t left = len;
    while (left > 0) {
        ssize_t n = read(fd, p, left);
        if (n == 0) return 0; // connection closed
        if (n < 0) {
            if (errno == EINTR) continue; // retry if interrupted
            perror("read");
            exit(1);
        }
        p += n;
        left -= (size_t)n;
    }
    return 1;
}

// send string message with 16-bit length prefix
static void send_message16(int fd, const char *msg) {
    uint16_t len = (uint16_t)strlen(msg);
    uint16_t nlen = htons(len); // convert to network byte order
    write_full(fd, &nlen, sizeof(nlen));
    if (len > 0) write_full(fd, msg, len);
}

// receive string message framed by 16-bit length prefix
static char* receive_message16(int fd) {
    uint16_t nlen;
    if (!read_full(fd, &nlen, sizeof(nlen))) return NULL; // no message
    uint16_t len = ntohs(nlen); // convert back to host byte order

    char *buf = (char*)malloc((size_t)len + 1);
    if (!buf) { perror("malloc"); exit(1); }
    if (len > 0) {
        if (!read_full(fd, buf, len)) { // read message body
            free(buf);
            return NULL;
        }
    }
    buf[len] = '\0'; // ensure null terminator
    return buf;
}

// floor validation helpers

int is_valid_floor(const char *floor) {
    if (floor[0] == 'B') { // basement floor (B1–B99)
        int num = atoi(floor + 1);
        if (num >= 1 && num <= 99)
            return 1;
    } else { // normal floor (1–999)
        for (int i = 0; floor[i] != '\0'; i++) {
            if (!isdigit(floor[i]))
                return 0; // invalid char
        }
        int num = atoi(floor);
        if (num >= 1 && num <= 999)
            return 1;
    }
    return 0; // invalid floor
}

// main client logic

int main(int argc, char *argv[]) {
    if (argc != 3) { // expect source and destination floors
        printf("Usage: ./call {source floor} {destination floor}\n");
        return EXIT_FAILURE;
    }

    char *source_floor = argv[1];
    char *destination_floor = argv[2];

    // validate both floors
    if (!is_valid_floor(source_floor) || !is_valid_floor(destination_floor)) {
        printf("Invalid floor(s) specified.\n");
        return EXIT_FAILURE;
    }

    // prevent sending request to same floor
    if (strcmp(source_floor, destination_floor) == 0) {
        printf("You are already on that floor!\n");
        return EXIT_FAILURE;
    }

    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
        perror("socket");
        printf("Unable to connect to elevator system.\n");
        return EXIT_FAILURE;
    }

    struct sockaddr_in server_addr;
    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(CONTROLLER_PORT); // port 3000 for controller

    // set address to local loopback
    if (inet_pton(AF_INET, "127.0.0.1", &server_addr.sin_addr) <= 0) {
        printf("Invalid address.\n");
        close(sock);
        return EXIT_FAILURE;
    }

    // attempt to connect to controller
    if (connect(sock, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) {
        printf("Unable to connect to elevator system.\n");
        close(sock);
        return EXIT_FAILURE;
    }

    char message[64];
    snprintf(message, sizeof(message), "CALL %s %s", source_floor, destination_floor); // build request

    send_message16(sock, message); // send framed message

    char *response = receive_message16(sock); // get controller reply
    if (!response) {
        printf("Error receiving data.\n");
        close(sock);
        return EXIT_FAILURE;
    }

    // handle response
    if (strncmp(response, "CAR", 3) == 0) { // car assigned
        char car_name[32];
        sscanf(response, "CAR %31s", car_name);
        printf("Car %s is arriving.\n", car_name);
    } else if (strncmp(response, "UNAVAILABLE", 11) == 0) {
        printf("Sorry, no car is available to take this request.\n");
    } else {
        printf("Unexpected response: %s\n", response);
    }

    free(response);
    close(sock);
    return EXIT_SUCCESS;
}
