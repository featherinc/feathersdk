// Handles the creation and management of sockets
#ifndef SCT_SOCKETS_H
#define SCT_SOCKETS_H

#define MAX_SOCKETS 32  // Keep under 256 since we use one byte for the socket index

#include <string.h>
#include <stdio.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>
#include <time.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>
#include <stdbool.h>
#include <pthread.h>
#include <stdatomic.h>
#include <poll.h>
#include "sct_error.h"
#include "sct_result.h"

#define CAN_PREFIX "can"
#define VCAN_PREFIX "vcan"

#define POLL_TIMEOUT_MS 1

typedef struct SocketEntry {
    bool stop_polling;
    pthread_t polling_thread;

    int sockfd;
    SocketType type;
    char name[SOCKET_NAME_MAX_LEN];  // Contains either the CAN interface name or the IP address endpoint

    // Only used for TCP sockets
    uint8_t tcp_buffer[TCP_BUF_SIZE];  // The buffer for the TCP socket
    uint16_t tcp_buf_len;  // The length of the TCP buffer
} SocketEntry;

// Holds all currently open sockets. They can be at any location in the array.
SocketEntry sockets[MAX_SOCKETS] = {0};

// Returns the current time in nanoseconds since linux board was last powered on.
static inline uint64_t currtime_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return -1;
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

// Adds a new socket to the sockets array and returns the index. Returns -1 if the socket could not be added.
// Assumes you have acquired the sockets mutex already
static int insert_socket(int sockfd, SocketType type, const char *name) {
    for (int i = 0; i < MAX_SOCKETS; i++) {
        if (sockets[i].type == SOCKET_TYPE_UNINITIALIZED) {
            // Create the socket
            sockets[i].stop_polling = false;
            sockets[i].sockfd = sockfd;
            sockets[i].type = type;
            strncpy(sockets[i].name, name, SOCKET_NAME_MAX_LEN-1);
            sockets[i].name[SOCKET_NAME_MAX_LEN-1] = '\0';
            sockets[i].tcp_buf_len = 0;

            // Determine the size of the buffer based on the socket type
            size_t size;
            if (type == SOCKET_TYPE_TCP) size = TCP_RECV_BUF_SIZE * sizeof(TcpSocketResult);
            else if (type == SOCKET_TYPE_CAN) size = CAN_RECV_BUF_SIZE * sizeof(CanSocketResult);
            else RAISE(SCTERR_USER, "Unhandled socket type: %d", type);

            // Create the result circular buffer
            socket_bufs[i].buffer = malloc(size);
            if (socket_bufs[i].buffer == NULL) 
                RAISE(SCTERR_SYSTEM, "Failed to allocate memory for buffer: %s: %s", name, strerror(errno));
            socket_bufs[i].start = 0;
            socket_bufs[i].count = 0;

            // Create the error circular buffer
            error_bufs[i].buffer = malloc(ERROR_RECV_BUF_SIZE * sizeof(ErrorSocketResult));
            if (error_bufs[i].buffer == NULL) 
                RAISE(SCTERR_SYSTEM, "Failed to allocate memory for error buffer: %s: %s", name, strerror(errno));
            error_bufs[i].start = 0;
            error_bufs[i].count = 0;

            return i;
        }
    }
    RAISE(SCTERR_USER, "Max number of sockets reached: %d", MAX_SOCKETS);
}

// Creates a new TCP socket and returns the index in the sockets array.
// Assumes you have acquired the sockets mutex already
static int create_tcp_socket(const char *endpoint) {    
    // Parse the IP address and optionally the port from the endpoint
    char ip[64];
    int port;
    int consumed = -1;    
    if (sscanf(endpoint, "%63[^:]:%d%n", ip, &port, &consumed) != 2) 
        RAISE(SCTERR_USER, "Endpoint must be in the format 'IP:port' (got '%s')", endpoint);
    if (consumed != (int)strnlen(endpoint, sizeof(ip))) RAISE(SCTERR_USER, "Failed parse IP/port from '%s'", endpoint);

    int sockfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sockfd < 0) RAISE(SCTERR_SYSTEM, "Failed to create TCP socket: %s:%d", ip, port);

    struct sockaddr_in server_addr = {0};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port);

    if (inet_pton(AF_INET, ip, &server_addr.sin_addr) <= 0) 
        RAISE_FINALLY(SCTERR_USER, close(sockfd), "Invalid IP address: %s", ip);
    if (connect(sockfd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
        RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed to connect to server: %s:%d", ip, port);

    // Set Nonblocking
    int flags = fcntl(sockfd, F_GETFL, 0);
    if (flags < 0) RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed to get file descriptor flags: %d", sockfd);
    if (fcntl(sockfd, F_SETFL, flags | O_NONBLOCK) < 0)
        RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed to set nonblocking mode for TCP socket: %s:%d", ip, port);

    int result = insert_socket(sockfd, SOCKET_TYPE_TCP, endpoint);
    if (result < 0) RAISE_TRACE_FINALLY(SCT_NO_OVERRIDE, close(sockfd), "Failed to add TCP socket: %s:%d", ip, port);
    return result;
}

// Creates a new CAN socket and returns the index in the sockets array.
// Assumes you have acquired the sockets mutex already
static int create_can_socket(const char *ifname) {
    if (strnlen(ifname, IFNAMSIZ) >= IFNAMSIZ) RAISE(SCTERR_USER, "CAN interface name too long: %s", ifname);
    int sockfd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sockfd < 0) RAISE(SCTERR_SYSTEM, "Failed to create CAN socket: %s", ifname);
    
    // Get the system-level index of the CAN interface
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ-1);
    ifr.ifr_name[IFNAMSIZ-1] = '\0';
    if (ioctl(sockfd, SIOCGIFINDEX, &ifr) < 0) 
        RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed ioctl on CAN socket: %s", ifname);

    // Enable/disable loopback mode on vcan interfaces
    if (strncmp(ifname, VCAN_PREFIX, strlen(VCAN_PREFIX)) == 0) {
        int loopback = 0;  // 1 = loopback, 0 = no loopback
        if (setsockopt(sockfd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &loopback, sizeof(loopback)) < 0)
            RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed to set loopback mode for CAN socket: %s", ifname);
    }
    
    // Bind the socket to the CAN interface
    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sockfd, (struct sockaddr *)&addr, sizeof(addr)) < 0) 
        RAISE_FINALLY(SCTERR_SYSTEM, close(sockfd), "Failed to bind CAN socket: %s", ifname);
    
    // Socket created, add it to the sockets array
    int result = insert_socket(sockfd, SOCKET_TYPE_CAN, ifname);
    if (result < 0) RAISE_TRACE_FINALLY(SCT_NO_OVERRIDE, close(sockfd), "Failed to add CAN socket: %s", ifname);
    return result;
}

// Creates a new socket. Raises an error if the socket name already exists, otherwise returns the socket index.
static int create_socket(SocketType type, const char *name) {
    // Check if the socket already exists, and return an error if it does
    for (int i = 0; i < MAX_SOCKETS; i++) {
        if (sockets[i].type == type && strcmp(sockets[i].name, name) == 0)
            RAISE_TRACE(SCT_NO_OVERRIDE, "Socket already exists: \"%s\"", name);
    }

    int result = -1;
    switch (type) {
        case SOCKET_TYPE_TCP:
            result = create_tcp_socket(name);
            break;
        case SOCKET_TYPE_CAN:
            result = create_can_socket(name);
            break;
        default:
            RAISE(SCTERR_USER, "Unhandled socket type: %d", type);
    }

    if (result < 0) RAISE_TRACE(SCT_NO_OVERRIDE, "Failed to create socket: \"%s\"", name);
    return result;
}

// Reads a CAN message from the socket and stores the result in the recv_buf.
static int handle_can_message(int sock_idx) {
    struct can_frame frame;
    int nbytes = read(sockets[sock_idx].sockfd, &frame, sizeof(frame));

    // Check if we failed to read a full can frame
    if (nbytes < 0) 
        RAISE(SCTERR_SYSTEM, "Failed to read CAN frame: %s", sockets[sock_idx].name)
    else if (nbytes < (int)sizeof(struct can_frame)) 
        RAISE(SCTERR_SYSTEM, "Incomplete CAN frame: %s", sockets[sock_idx].name)
    if (frame.can_dlc > CAN_DATA_SIZE) 
        RAISE(SCTERR_OVERFLOW, "CAN DLC %d exceeds max %d: %s", frame.can_dlc, CAN_DATA_SIZE, sockets[sock_idx].name);

    // Add the result to the can buffer
    CanSocketResult* buf = (CanSocketResult*)socket_bufs[sock_idx].buffer;
    int buf_idx = socket_bufs[sock_idx].count % CAN_RECV_BUF_SIZE;

    buf[buf_idx].timestamp = currtime_ns();
    buf[buf_idx].can_id = frame.can_id;
    buf[buf_idx].dlc = frame.can_dlc;
    memcpy(buf[buf_idx].data, frame.data, frame.can_dlc);
    atomic_fetch_add_explicit(&socket_bufs[sock_idx].count, 1, memory_order_release);

    return 0;
}

// Reads a TCP message from the socket and calls the handler with the parsed message.
static int handle_tcp_message(int sock_idx) {
    char buf[128];

    // Read available TCP data, check for any errors
    int n = read(sockets[sock_idx].sockfd, buf, sizeof(buf));
    if (n == 0)
        RAISE(SCTERR_SYSTEM, "TCP connection closed: %s", sockets[sock_idx].name)
    else if (n < 0) {
        if (errno != EWOULDBLOCK && errno != EAGAIN) 
            RAISE(SCTERR_SYSTEM, "Failed to read TCP frame: %s", sockets[sock_idx].name)
        return 0;
    }

    // We have data, append to TCP buffer
    if (sockets[sock_idx].tcp_buf_len + n > TCP_BUF_SIZE) 
        RAISE_FINALLY(SCTERR_OVERFLOW, sockets[sock_idx].tcp_buf_len = 0, "TCP overflow: %s", sockets[sock_idx].name)
    memcpy(&sockets[sock_idx].tcp_buffer[sockets[sock_idx].tcp_buf_len], buf, n);
    sockets[sock_idx].tcp_buf_len += n;
    
    // Process complete Modbus messages
    while (sockets[sock_idx].tcp_buf_len >= 7) {
        uint8_t* buf_ptr = sockets[sock_idx].tcp_buffer;
        uint16_t total_len = ((uint16_t)(buf_ptr[4] << 8) | (uint16_t)(buf_ptr[5])) + 6;

        if (total_len > TCP_BUF_SIZE) {
            sockets[sock_idx].tcp_buf_len = 0;
            RAISE(SCTERR_OVERFLOW, "TCP frame length %d too long: %s", total_len, sockets[sock_idx].name);
        }
        
        if (sockets[sock_idx].tcp_buf_len < total_len) break;  // Wait for complete frame
        
        // Copy the frame to the result buffer
        TcpSocketResult* buf = (TcpSocketResult*)socket_bufs[sock_idx].buffer;
        int buf_idx = socket_bufs[sock_idx].count % TCP_RECV_BUF_SIZE;

        memcpy(buf[buf_idx].tcp_buffer, buf_ptr, total_len);
        buf[buf_idx].timestamp = currtime_ns();
        buf[buf_idx].tcp_buf_len = total_len;
        atomic_fetch_add_explicit(&socket_bufs[sock_idx].count, 1, memory_order_release);
        
        // Remove processed frame
        sockets[sock_idx].tcp_buf_len -= total_len;
        memmove(buf_ptr, buf_ptr + total_len, sockets[sock_idx].tcp_buf_len);
    }

    return 0;
}

// If one of the other message handlers raises an error, this function is called to store the error in the err buffer.
static int handle_error_message(int sock_idx) {
    ErrorSocketResult* buf = (ErrorSocketResult*)error_bufs[sock_idx].buffer;
    int buf_idx = error_bufs[sock_idx].count % ERROR_RECV_BUF_SIZE;

    // Store the error in the buffer
    buf[buf_idx].timestamp = currtime_ns();
    buf[buf_idx].err_type = get_err_type();
    get_err_str(buf[buf_idx].err_msg);
    atomic_fetch_add_explicit(&error_bufs[sock_idx].count, 1, memory_order_release);

    return 0;
}

// Background thread to poll for new messages, then store them into the recv_buf
static void* background_polling_thread(void* arg) {
    int sock_idx = (int)(intptr_t)arg;

    struct pollfd poll_fds[1];
    poll_fds[0].fd = sockets[sock_idx].sockfd;
    poll_fds[0].events = POLLIN;

    while (!sockets[sock_idx].stop_polling) {
        // Poll for new data. Return after POLL_TIMEOUT_MS milliseconds if no data to check continue polling
        int poll_result = poll(poll_fds, 1, POLL_TIMEOUT_MS);
        if (poll_result < 0) {
            set_err_str("Poll error: %s\n", strerror(errno));
            handle_error_message(sock_idx);
            continue;
        }

        if (!(poll_fds[0].revents & POLLIN)) continue;  // No data available, continue polling

        // Handle the message from the socket
        int handle_result = -1;
        if (sockets[sock_idx].type == SOCKET_TYPE_CAN)
            handle_result = handle_can_message(sock_idx);
        else if (sockets[sock_idx].type == SOCKET_TYPE_TCP)
            handle_result = handle_tcp_message(sock_idx);
        else 
            set_err_str("Unhandled socket type: %d\n", sockets[sock_idx].type);

        // If an error occurred, store the error in the error buffer
        if (handle_result < 0) handle_error_message(sock_idx);
    }
    return NULL;
}

/**
 * @brief Adds a new endpoint to the sockets array. Assumes you have acquired the sockets mutex already.
 * 
 * @param ep The endpoint to add.
 * @return The socket index on success, -1 on error (sets err_str)
 */
FUNCTION_EXPORT int add_endpoint(const char *ep) {
    SocketType type = SOCKET_TYPE_TCP;
    if (strncmp(ep, CAN_PREFIX, strlen(CAN_PREFIX)) == 0 || strncmp(ep, VCAN_PREFIX, strlen(VCAN_PREFIX)) == 0) {
        type = SOCKET_TYPE_CAN;
    }

    // Create the socket
    int sock_idx = create_socket(type, ep);
    if (sock_idx < 0) RAISE_TRACE(SCT_NO_OVERRIDE, "Failed to add endpoint: \"%s\"", ep);

    // Start the background polling thread
    if (pthread_create(&sockets[sock_idx].polling_thread, NULL, background_polling_thread, (void*)(intptr_t)sock_idx) != 0) {
        RAISE_TRACE(SCTERR_SYSTEM, "Failed to create background polling thread for socket: \"%s\"", ep);
    }

    return sock_idx;
}

/**
 * @brief Removes an endpoint from the sockets array. Assumes you have acquired the sockets mutex already.
 * 
 * @param ep The endpoint to remove.
 * @return 0 on success, -1 on error (sets err_str)
 */
FUNCTION_EXPORT int remove_endpoint(int sock_idx) {
    // Make sure the socket exists and is initialized
    if (sock_idx < 0 || sock_idx >= MAX_SOCKETS) RAISE_TRACE(SCT_NO_OVERRIDE, "Invalid socket index: %d", sock_idx);
    if (sockets[sock_idx].type == SOCKET_TYPE_UNINITIALIZED) 
        RAISE_TRACE(SCT_NO_OVERRIDE, "Socket already removed: %d", sock_idx);

    bool had_error = false;

    // Stop the background polling thread
    sockets[sock_idx].stop_polling = true;
    int join_result = pthread_join(sockets[sock_idx].polling_thread, NULL);
    if (join_result != 0) {
        had_error = true;
        set_err_str("Failed to stop polling thread for socket: \"%s\": %s", sockets[sock_idx].name, strerror(errno));
    }

    // Attempt to close the socket
    if (close(sockets[sock_idx].sockfd) != 0) {
        had_error = true;
        set_err_str("Failed to close socket \"%s\": %s", sockets[sock_idx].name, strerror(errno));
    }

    // Remove the socket from the array
    sockets[sock_idx].type = SOCKET_TYPE_UNINITIALIZED;

    // Free the buffer
    free(socket_bufs[sock_idx].buffer);
    socket_bufs[sock_idx].buffer = NULL;

    if (had_error) RAISE_TRACE(SCTERR_SYSTEM, "Failure when closing socket at index %d: %s", sock_idx, strerror(errno));
    return 0;
}

/**
 * @brief Closes and clears all registered sockets. Assumes you have acquired the sockets mutex already.
 * 
 * Closes all socket file descriptors and resets the socket array.
 * 
 * @return 0 on success, -1 on error (sets err_str)
 */
 FUNCTION_EXPORT int clear_all_sockets() {
    bool had_error = false;

    for (int i = 0; i < MAX_SOCKETS; i++) {
        if (sockets[i].type != SOCKET_TYPE_UNINITIALIZED) {
            int remove_result = remove_endpoint(i);
            if (remove_result < 0) {
                had_error = true;
                set_err_str("Failed to remove socket at index %d: %s", i, strerror(errno));
            }
        }
    }

    if (had_error) RAISE_TRACE(SCTERR_SYSTEM, "Failed to clear all sockets: %s", strerror(errno));
    return 0;
}


FUNCTION_EXPORT void on_fork_reset() {
    for (int i = 0; i < MAX_SOCKETS; i++) {
        sockets[i].type = SOCKET_TYPE_UNINITIALIZED;
    }
}

// Snapshot of the circular buffer for a socket. Used to pass to the python thread.
typedef struct SocketCircularBufferSnapshot {
    void *buffer;    // Pointer to the buffer
    uint64_t start;  // Index of first result that hasn't been processed by python yet. Only modified by python thread.
    uint64_t count;  // Last atomic count value
    uint32_t size;   // Size of the buffer
    SocketType type; // Type of the socket
} SocketCircularBufferSnapshot;

/**
 * @brief Gets the result buffer for a socket.
 * 
 * @param sock_idx The index of the socket to get the buffer for
 * @param get_error Whether to get the error buffer instead of the result buffer
 * @return A snapshot of the circular buffer
 */
FUNCTION_EXPORT SocketCircularBufferSnapshot get_socket_result_buffer_snapshot(int sock_idx, bool get_error) {
    // Determine the size of the buffer based on the socket type, or if we are getting the error buffer
    uint32_t size = 0;
    SocketType type;
    if (get_error) {
        size = ERROR_RECV_BUF_SIZE;
        type = SOCKET_TYPE_ERROR;
    } else {
        type = sockets[sock_idx].type;
        if (type == SOCKET_TYPE_TCP) size = TCP_RECV_BUF_SIZE;
        else if (type == SOCKET_TYPE_CAN) size = CAN_RECV_BUF_SIZE;
    }

    // Get the buffer to use based on whether we are getting the error buffer or the result buffer
    SocketCircularBuffer* buf = get_error ? error_bufs : socket_bufs;

    // Update the start index to the next unprocessed result
    uint64_t count = atomic_load_explicit(&buf[sock_idx].count, memory_order_acquire);
    uint64_t start = buf[sock_idx].start;
    buf[sock_idx].start = count;

    return (SocketCircularBufferSnapshot){
        .buffer = buf[sock_idx].buffer, .start = start, .count = count, .size = size, .type = type,
    };
}

#endif // SCT_SOCKETS_H