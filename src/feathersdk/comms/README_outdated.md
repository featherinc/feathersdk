# Feather Communications Module

## Comms Manager

The CommsManager() handles (or will eventually handle) all communications between the brains and body of feather.

We wish to ensure the CommsManager is resilient to stress-tests including multi-threading (we don't really do
anything with the system other than interacting with kernel-level commands, so we don't have to worry about
multiprocessing[1]). To do this, we:

1. Ensure CommsManager is a singleton (there is only ever one object instance for the lifetime of the program, even
   between threads). The creation of the initial singleton is done after acquiring a thread lock.
2. Use a thread lock when changing anything about the state of the CommsManager (EG: adding/removing a socket,
   adding a new function to the callbacks, etc.). However, acquiring this lock is pretty slow, so we only do it on
   these state-changes instead of message sends/receives.

[1] ~technically~ there is one problem currently with multiprocessing on linux systems: if you use `fork()` to create
the new process, it will inherit the exact memory state of the parent, including any system locks, buffers, etc. Locks
do not work after a fork and thus have to be reset. Currently, I don't have anything to check for this. I'll add it in
if we end up needing it. Current work around is to just set the multiprocessing process creation method to `spawn`.

## Socketcan_tcp

Our C library code for sending communications over sockets.

### Compilation

Compile with:

```bash
gcc -fvisibility=hidden -shared -O3 -march=native -flto -fPIC -o libsocketcantcp.so socketcan_tcp.c
```

To get as many optimizations as I know we safely can. Overview of cmd args:

- `-fvisibility=hidden`: marks functions as "hidden" visibility by default. Allows the compiler to inline/optimize them
  as much as possible without needing to keep them as actual functions that can be called externally. This is why we
  manually set the visibility of exported functions in the `FUNCTION_EXPORT` macro
- `-shared -fPIC`: compile as a shared library (on linux, a `.so` dynamically loaded library file), and use Position
  Independent Code (PIC).
- `-O3 -march=native`: use the highest optimizations and compile it as optimized as possible for the currently running
  (native) system. We don't care about running this code on any other machine, so tell the compiler to feel free to use
  any specialized instructions on this current machine's architecture.
- `-flto`: enable link-time optimizations. Apparently, this isn't enabled by default with -O3? Might not be that
  important to us since we already set hidden visibility and we don't have that many files/functions, but might as
  well enable it. Maybe I'll test it later...

### Python Interface

Socketcan_tcp gets compiled into a shared library (.so file) which is loaded by python so that socket communication is
as fast as possible. The `__init__.py` file will automatically compile and load the library when you attempt to call
its functions.

Python calls C functions using the *ctypes* library. To do this, you must maintain a ctypes version of any types or
structs that are passed between function calls. The main work of this is with the `SocketResult` class which must
be kept up-to-date manually with it's corresponding struct in the `sct_result.h` file. There are also a bunch of
constants, enums, and a function type that must be kept in sync. But, I don't expect these to change too often if at
all.

### Errors

There are 2 main ways of transferring error information between the C code and Python:

1. All function calls that can fail will return -1 on error and 0 on success. In the event of an error, the Python
   side must call the `get_err_message()` and `get_err_type()` functions to get the error info.
2. Errors occurring during socket polling (that are not critical) will not be able to raise in Python in the same way.
   Instead, we store the error information in the `SocketResult` which should be handled by the `CommsManager`'s
   callback function (logged, notify user, etc.).

### Multithreading

In order to make messages sending + receiving as fast as possible, we try to keep as much of the critical loop in C
as possible without making a developer nightmare. This allows us to both avoid the slowness of python, and not have
to deal with any GIL-slowdowns either.

Every time we add a new endpoint, we create a new thread whose job is to poll for messages on that socket, and store
them in a buffer. Python will periodically go through all active buffers and handle all messages that have not yet
been handled. Each buffer is a cirular-buffer, so no new buffers have to be created, and python can directly access
any data within that buffer.

The only abstraction we need to prevent race conditions is a single atomic integer count. This count stores the total
number of messages that have ever been written to that buffer. The reading thread will write any new message at
`count % buffer_size`, and the python thread only ever has to read the count, and keep track of the last count it
has already handled. From this, the python thread can read any new messages, and detect whether or not some messages
were dropped. Only problem is that we have to make sure the buffer size is large enough that it can definitely store
as many messages are received for that socket before the next python handling.

### Misc Extra

- Why not use a union{} for elements in SocketResult that can overlap? Answer: it looks gross and requires
  multiple.more.attribute.calls to handle in C, and looks approximately 3.7-times worse than that in Python ctypes. It
  would only save us 10's of bytes of space since we only expect to ever be building one SocketResult (and on the
  stack no less) at a time as we call the handler functions.
