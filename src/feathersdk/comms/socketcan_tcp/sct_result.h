// Result struct that is passed to the handler functions
#ifndef SCT_RESULT_H
#define SCT_RESULT_H

#include "sct_error.h"

#define CAN_DATA_SIZE 8
#define TCP_BUF_SIZE 512
#define SOCKET_NAME_MAX_LEN 32
#define CAN_RECV_BUF_SIZE (1024 * 8)
#define TCP_RECV_BUF_SIZE 512
#define ERROR_RECV_BUF_SIZE 64

typedef enum SocketType {
    SOCKET_TYPE_UNINITIALIZED = 0,
    SOCKET_TYPE_CAN = 1,
    SOCKET_TYPE_TCP = 2,
    SOCKET_TYPE_ERROR = 3,
} SocketType;

typedef struct __attribute__((packed)) CanSocketResult {
    uint64_t timestamp;
    uint8_t dlc;
    uint32_t can_id;
    uint8_t data[CAN_DATA_SIZE];
} CanSocketResult;

typedef struct __attribute__((packed)) TcpSocketResult {
    uint64_t timestamp;
    uint32_t tcp_buf_len;
    uint8_t tcp_buffer[TCP_BUF_SIZE];
} TcpSocketResult;

typedef struct __attribute__((packed)) ErrorSocketResult {
    uint64_t timestamp;
    uint8_t err_type;
    uint8_t err_msg[MAX_ERR_STR_LEN];
} ErrorSocketResult;

typedef struct SocketCircularBuffer {
    void *buffer;
    uint64_t start;  // Index of first result that hasn't been processed by python yet. Only modified by python thread.
    // Number of results that have ever been written to buffer. Both C and python threads use this. Only increments.
    // Make sure the Python thread reads this atomically *before* any processing, and C thread writes *after* completion
    _Atomic uint64_t count;
} SocketCircularBuffer;

// Buffers to quickly store results from the polling loop to be processed by the handler.
// Memory usage: 4 [can] * 8 * 1024 * (4 + 8 + 1) + 2 [tcp] * 512 * (4 + 512) + 6 [error] * 64 * (1 + 1024) = ~1.3 MB
SocketCircularBuffer socket_bufs[MAX_SOCKETS] = {0};
SocketCircularBuffer error_bufs[MAX_SOCKETS] = {0};


#endif // SCT_RESULT_H