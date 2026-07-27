from feathersdk.comms.comms_manager import *
from .._testing_utils import *
from ..conftest import init_testing_logging, COMMS_MANAGER_CONFIG, remove_all_vcan_interfaces, MP_CONTEXT_METHOD
from feathersdk.comms.socketcan_tcp import CanSocketResult
from feathersdk.utils import FeatherSubProcess, currtime, timediff
from feathersdk.utils.feathertypes import *
from timeit import default_timer
import time
import os
import pytest
import traceback
import random
import os
import threading
import multiprocessing as mp
from filelock import FileLock
from canopen.objectdictionary import ObjectDictionary, ODVariable, ODArray


_PRINT_DEBUG = False  # Print debug for all CAN messages. Sends smaller number of messages unless _FULL_DEBUG is True
_FULL_DEBUG = False
MP_RUN_TIME = 10.0
_USE_SMALL_NUMBERS = is_slow_test_system()

NUM_MP_VCAN_PROCESSES = 3 if _USE_SMALL_NUMBERS else 6
NUM_MANY_PROCESS_VCANS = 3 if _USE_SMALL_NUMBERS else 7
MANY_PROCESS_MANY_VCANS_CANS_PER = 2 if _USE_SMALL_NUMBERS else 3
NUM_REPEAT_VCAN_ITERS = 2 if _USE_SMALL_NUMBERS else 7
NUM_VCAN_MESSAGES = 4 if _USE_SMALL_NUMBERS else 15
KILL_ID = NUM_VCAN_MESSAGES * 2 + 1

# Minimum speed in messages per second that we expect to be able to send on a vCAN interface. This can be a lot faster
# on desktops, but on the jetson nano, this seems to be a good minimum. Still should be much faster than the 3000/sec
# or so we'd expect on actual CAN bus.
MIN_VCAN_MESSAGE_SPEED = 3_000.0 if is_testing_on_jetson() else 10_000.0

_START_TIME = time.monotonic_ns()

def printdb(*args, flush: bool = True, **kwargs) -> None:
    if _PRINT_DEBUG:
        tdus = (time.monotonic_ns() - _START_TIME)//1000
        print(f'[{tdus:09d}]us   [{tdus/1000000.0:06.2f}]s   ', *args, flush=flush, **kwargs)


def _get_my_start_kill_ids(messenger_id: int) -> tuple[int, int]:
    start_id = messenger_id * (KILL_ID + 1)
    kill_id = start_id + KILL_ID
    return start_id, kill_id


def _reset_comms_manager_load(comms_manager: CommsManagerType) -> None:
    """Reset all loads on the comms manager to 0"""
    for et in comms_manager._msg_loads.values():
        et.reset()


def _get_next_echo_can_id(can_id: int) -> int:
    return can_id + NUM_VCAN_MESSAGES


def _echo_process(vcan_interfaces: list[str], messenger_id: int) -> str:
    """Echos back any message it receives over a vCAN interface, adding `NUM_VCAN_MESSAGES` to the id and same bytes.
    
    Assumes the vCAN interface is already up and running. Once the process receives the id "0xDEAD", it terminates. 
    Process runs for `run_time` seconds then closes the comms manager and returns None.
    """
    init_testing_logging(log_init_info=False)

    eid = f"{os.getpid()}-[{'+'.join(vcan_interfaces)}]-{messenger_id} ECHO: "
    try:
        printdb(f"{eid} Echo process started for {vcan_interfaces}")
        my_start_id, my_killid = _get_my_start_kill_ids(messenger_id)
        mcr_start, mcr_end = my_start_id, _get_next_echo_can_id(my_start_id)
        printdb(f"{eid} My message recv range: [{mcr_start}, {mcr_end}), kill id: {my_killid}")

        should_terminate = False
        message_handler_tb = None
        def on_message_handler(result: CanSocketResult) -> None:
            try:
                nonlocal should_terminate, message_handler_tb

                can_id, data = result.can_id_no_flags, result.data
                
                if can_id == my_killid:
                    printdb(f"{eid} received kill message: {can_id}", data)
                    should_terminate = True
                    return
                elif can_id < mcr_start or can_id >= mcr_end:
                    return
                printdb(f"{eid} aa received message: {can_id}", data, _get_next_echo_can_id(can_id))
                
                can_id = _get_next_echo_can_id(can_id)
                printdb(f"{eid} Sending message back: {can_id} {data}")
                
                comms_manager.cansend(result.socket_name, True, can_id, data)
                printdb(f"{eid} Message sent successfully")

                # Need to do this to prevent any overload errors, fine since it's just vCAN
                _reset_comms_manager_load(comms_manager)
            except Exception as e:
                message_handler_tb = traceback.format_exc()
                return

        comms_manager = initialize_comms_manager(COMMS_MANAGER_CONFIG)
        comms_manager.add_callback(on_message_handler)
        comms_manager.add_endpoint(vcan_interfaces)

        start_time = currtime()
        printdb(f"{eid} Echo process started, running for {MP_RUN_TIME} seconds")
        while not should_terminate and timediff(start_time) < MP_RUN_TIME:
            if message_handler_tb is not None:
                raise Exception(f"{eid} Error in echo process message handler: {message_handler_tb}")
            time.sleep(0.01)
        
        if timediff(start_time) >= MP_RUN_TIME:
            printdb(f"{eid} Echo process terminated due to out of time", flush=True)
    except:
        return f"{eid} Error in echo process: {traceback.format_exc()}"
    return ""


def _get_send_id_and_data(iface: str, start_id: int, loop_idx: int) -> tuple[int, bytes]:
    """Get the next send id and data for a message."""
    # Data is 2 bytes for the id, and 6 bytes for the vCAN interface name (padded with '0's at front)
    canname_bytes = iface.zfill(6).encode('ascii')
    return start_id + loop_idx, bytes.fromhex(f"{(start_id + loop_idx):04X}") + canname_bytes


def _send_messages_mp(vcan_interfaces: list[str], messenger_id: int, msg_wait_time: float, single_message_mode: bool = False) -> str:
    """Send messages to a vCAN echo interface and receive them back.
    
    Pseudocode

    - Calculate my_start_id and my_killid using _get_my_start_kill_ids(messenger_id)
    - Repeat NUM_REPEAT_VCAN_ITERS times:
        - for i in range(NUM_VCAN_MESSAGES):
            - Send a message to each vCAN in a burst
                * The send_id and send_data are generated by _get_send_id_and_data(iface, my_start_id, i)
            - Wait for the messages to be received
            - Check that the messages are received correctly
                * The expected response is _get_next_echo_can_id(send_id) and send_data
    - Send a kill message to the echo process. Uses my_killid and bytes([0xFF] * 8)
    """
    init_testing_logging(log_init_info=False)

    eid = f"{os.getpid()}-[{'+'.join(vcan_interfaces)}]-{messenger_id}: "
    my_start_id, my_killid = _get_my_start_kill_ids(messenger_id)

    printdb(f"{eid} My start id: {my_start_id}, my kill id: {my_killid}")
    printdb(f"{eid} My message recv range: [{_get_next_echo_can_id(my_start_id)}, {my_killid})")

    random.seed(sum(hash(iface) for iface in vcan_interfaces) + messenger_id)

    def _get_msg_uid(can_id: int, iface: str) -> MsgUIDType:
        return MsgUIDType(f"{iface}-{can_id}")

    try:
        recv_messages = None
        def on_message_handler(result: CanSocketResult) -> None:
            can_id, data = result.can_id_no_flags, result.data
            
            if can_id < _get_next_echo_can_id(my_start_id) or can_id >= my_killid:
                return
            
            recv_messages[result.socket_name].append((can_id, data))
            printdb(f"{eid} Received message back: {can_id} on {result.socket_name}, motor uid: {_get_msg_uid(can_id, result.socket_name)}, data: {data}")
        
        last_expected_id, last_motor_id = {}, {}
        err_in_msg_checker = ''
        def _single_message_checker(result: CanSocketResult) -> MsgUIDType:
            nonlocal err_in_msg_checker

            exp_id, mid = last_expected_id[result.socket_name], last_motor_id[result.socket_name]

            motor_id = result.can_id_no_flags
            if motor_id == mid:
                printdb("Error #1")
                return None
            
            if motor_id != exp_id:
                printdb("Error #2")
                err_in_msg_checker = f"Expected motor ID {exp_id}, got {motor_id} on {result.socket_name}"
                return MsgUIDType(None)
            
            printdb(f"{eid} Message checker - Expected motor ID {exp_id}, got {motor_id} on {result.socket_name}, motor uid: {_get_msg_uid(motor_id, result.socket_name)}")
            return _get_msg_uid(motor_id, result.socket_name)

        comms_manager = initialize_comms_manager(COMMS_MANAGER_CONFIG)
        comms_manager.add_callback(on_message_handler)

        comms_manager.add_endpoint(vcan_interfaces)
        if single_message_mode:
            for iface in vcan_interfaces:
                comms_manager.register_single_msg_checker(iface, _single_message_checker)
            comms_manager.set_single_message_mode(True)
        
        time.sleep(0.5)  # Give the comms manager a chance to start up

        def _send_kill():
            for iface in vcan_interfaces:
                printdb(f"{eid} Sending kill message {my_killid} on {iface}")
                msg_uid = _get_msg_uid(my_killid, iface)
                comms_manager.cansend(iface, True, my_killid, bytes([0xFF] * 8), msg_uid)

        for ri in range(NUM_REPEAT_VCAN_ITERS):
            printdb(f"{eid} Beginning send/recv loop #{ri}\n")
            for i in range(NUM_VCAN_MESSAGES):
                recv_messages = {iface: [] for iface in vcan_interfaces}
                expected = {}

                # Send one message to each vCAN in a burst
                for iface in vcan_interfaces:
                    send_id, send_data = _get_send_id_and_data(iface, my_start_id, i)
                    expected[iface] = (_get_next_echo_can_id(send_id), send_data)

                    printdb(f"{eid} ({ri}-{i}) Sending message {i} on {iface}, motor uid: {_get_msg_uid(expected[iface][0], iface)} - ", send_id, send_data)
                    
                    last_expected_id[iface], last_motor_id[iface] = expected[iface][0], send_id
                    comms_manager.cansend(iface, True, send_id, send_data, _get_msg_uid(expected[iface][0], iface))

                    if is_testing_in_vm() or is_testing_on_jetson():
                        time.sleep(RECV_VCAN_MSG_SLEEP * (random.random() * 0.1 + 0.95))
                
                def _et_func():
                    if all(len(recv_messages[iface]) > 0 for iface in vcan_interfaces):
                        return True
                    return None
                try:
                    exponential_timeout(2.1 * 1 / PROCESS_RESULTS_HZ, _et_func)
                except TimeoutError:
                    pass

                # Check that we received the expected messages
                for iface in vcan_interfaces:
                    msgs = recv_messages[iface]
                    assert err_in_msg_checker == '', f"{eid} ({ri}-{i}) Error in message checker: {err_in_msg_checker} on {iface}"
                    assert len(msgs) > 0, f"{eid} ({ri}-{i}) Did not receive message for idx {i} on {iface}"
                    assert len(msgs) == 1, f"{eid} ({ri}-{i}) Received {len(msgs)} messages for idx {i} on {iface}"
                    assert msgs[0] == expected[iface], f"{eid} ({ri}-{i}) Bad message: {msgs[0]} != {expected[iface]} on {iface}"

                    # Need to do this to prevent any overload errors, fine since it's just vCAN
                    _reset_comms_manager_load(comms_manager)
        
        printdb(f"{eid} Sending dead message: {my_killid}")
        _send_kill()
        time.sleep(0.1)  # Give the process a chance to receive the dead message
    except Exception as e:
        printdb(f"{eid} Error ocurred, sending dead message {my_killid} - {traceback.format_exc()}")
        try:
            _send_kill()
        except Exception as e:
            pass
        return f"{eid} Error in send process: {traceback.format_exc()}"
    return ""


def _get_if_groups(vcan_interfaces: list[str], cans_per: int) -> list[list[str]]:
    """Get the groups of vCAN interfaces to test."""
    return [vcan_interfaces[i:i+cans_per] for i in range(0, len(vcan_interfaces), cans_per)]


def _test_send_message_vcan(
    vcan_interface: Union[str, list[str]], 
    messenger_ids: list[int], 
    cans_per: int, 
    single_message_mode: bool = False
) -> str:
    """Test sending messages to a vCAN interface and receiving them back.
    
    Spawns new processes to send and echo back messages over the vCAN interfaces.

    Args:
        vcan_interface: The vCAN interface to test, or a list of vCAN interfaces to test.
        messenger_ids: The ids of the messenger processes. Message id's will be in the range [messenger_id, 
            messenger_id + KILL_ID) for each messenger_id in messenger_ids. Any messages outside that range are ignored.
        cans_per: Number of CAN interfaces to test per process. Will split the vCAN interfaces into this many groups.
        single_message_mode: Whether to test in single message mode. Can only be used with one messenger id, otherwise
            messages would clash when multiple processes are sending messages. Fine to use with multiple vCANs.
    """
    if len(messenger_ids) > 1 and single_message_mode:
        raise ValueError("Single message mode cannot be used with multiple messenger ids")
    
    interfaces = [vcan_interface] if isinstance(vcan_interface, str) else vcan_interface
    if_groups = _get_if_groups(interfaces, cans_per)

    echo_results, send_results = [], []
    printdb(f"Starting with {2 * NUM_MP_VCAN_PROCESSES * len(if_groups)} total processes")
    with mp.get_context(MP_CONTEXT_METHOD).Pool(processes=2 * NUM_MP_VCAN_PROCESSES * len(if_groups)) as pool:
        for if_group in if_groups:
            for messenger_id in messenger_ids:
                echo_results.append(pool.apply_async(_echo_process, (if_group, messenger_id)))
        time.sleep(0.3)  # Give the echo processes a chance to start up
        for if_group in if_groups:
            for messenger_id in messenger_ids:
                send_results.append(pool.apply_async(_send_messages_mp, (if_group, messenger_id, single_message_mode)))

        start_time = currtime()
        while timediff(start_time) < MP_RUN_TIME:
            for result in send_results + echo_results:
                if not result.ready():
                    break
            else:
                break
            time.sleep(0.01)
        else:
            raise TimeoutError("Test timed out")
        
        all_errors = [r.get() for r in send_results + echo_results if r.get() != ""]
        errs_str = '\n'.join(all_errors)
        assert len(all_errors) == 0, f"Test returned errors: \n{errs_str}"


def teardown_module() -> None:
    """Reset the comms manager after all tests complete. Remove all vCAN interfaces."""
    get_comms_manager().reset()
    remove_all_vcan_interfaces()

def setup_module() -> None:
    """Setup the comms manager before all tests run."""
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def test_single_instance() -> None:
    assert get_comms_manager() is get_comms_manager()

def test_send_message_vcan() -> None:
    _test_send_message_vcan(spawn_new_vcans(1)[0], [0], 1)

def test_many_processes_vcan() -> None:
    _test_send_message_vcan(spawn_new_vcans(1)[0], list(range(NUM_MP_VCAN_PROCESSES)), 1)

@pytest.mark.flaky(reruns=2)
def test_many_processes_many_vcans() -> None:
    vcans = spawn_new_vcans(NUM_MANY_PROCESS_VCANS)
    _test_send_message_vcan(vcans, list(range(NUM_MP_VCAN_PROCESSES)), MANY_PROCESS_MANY_VCANS_CANS_PER)

def test_single_message_mode_on_multiprocessing() -> None:
    _test_send_message_vcan(spawn_new_vcans(NUM_MANY_PROCESS_VCANS), [0], MANY_PROCESS_MANY_VCANS_CANS_PER, True)

@pytest.mark.skipif(is_slow_test_system(), reason="message sending not fast enough in slow systems to overload")
def test_overload_can_bus(vcan_iface: str) -> None:
    """We check that overload happens at different rates for different sleep times"""
    comms_manager = get_comms_manager().reset()
    old_disable_val = comms_manager.config.DANGEROUS_disable_overload_checks

    try:
        object.__setattr__(comms_manager.config, "DANGEROUS_disable_overload_checks", False)
        comms_manager.add_endpoint([vcan_iface])

        def _burst_messages(sleep_time: float, overload_max: int, overload_min: int) -> None:
            burst_idx = -1
            for i in range(500):
                try:
                    comms_manager.cansend(vcan_iface, True, 0, bytes([0] * 8))
                    if sleep_time > 0:
                        time.sleep(sleep_time)
                except EndpointOverloadError:
                    burst_idx = i
                    break
            
            if overload_max > 0:
                assert burst_idx != -1, f"Burst messages didn't overload {comms_manager._msg_loads[comms_manager._name_to_ep[vcan_iface].socket_idx]}"
                assert overload_min <= burst_idx <= overload_max, \
                    f"Burst overload limit out of range: {burst_idx}, expected [{overload_min}, {overload_max}]"
            else:
                assert burst_idx == -1, f"Burst messages overloaded: {burst_idx}"
        
        # Bursting does overload
        _burst_messages(0.0, 125, 110)
        _reset_comms_manager_load(comms_manager)
        _burst_messages(0.1/1000.0, 200, 165)  # 100us sleep time
        _reset_comms_manager_load(comms_manager)
        _burst_messages(1/1000.0, -1, -1)  # 1ms sleep time (should be ok)
        _reset_comms_manager_load(comms_manager)

        # Bursting, then waiting a bit, works fine
        _burst_messages(0.0, 125, 110)
        time.sleep(0.3)
        for _ in range(10):
            comms_manager.cansend(vcan_iface, True, 0, bytes([0] * 8))
    finally:
        object.__setattr__(comms_manager.config, "DANGEROUS_disable_overload_checks", old_disable_val)


def test_no_enable_can() -> None:
    comms_manager = get_comms_manager().reset()
    with pytest.raises(CanSystemError, match=f"\"vcan999999\" is not enabled"):
        comms_manager.add_endpoint(["vcan999999"])


_SMM_LOCK = "./.single_message_mode_test.lock"
_SMM_FILE = "./.single_message_mode_test.txt"
_NOT_MID = 2**28 - 1


def _single_message_mode_echo_process(iface: str) -> None:
    """Runs for at most MP_RUN_TIME seconds, reading from the _SMM_FILE and sending messages to the vCAN interface.
    
    Kills itself when it reads 'kill', does nothing when it reads an empty string, and any other string is treated as
    an integer CAN_ID to send back to the interface.
    """
    init_testing_logging(log_init_info=False)

    comms_manager = initialize_comms_manager(COMMS_MANAGER_CONFIG)
    comms_manager.add_endpoint([iface])

    t = default_timer()
    while default_timer() - t < MP_RUN_TIME:
        with FileLock(_SMM_LOCK, timeout=MP_RUN_TIME - (default_timer() - t), mode=0o666):
            with open(_SMM_FILE, "r") as f:
                data = f.read()
            
            if data == 'kill':
                printdb(f"{os.getpid()} ECHO PROCESS - Received kill message")
                break
            elif data != '':
                printdb(f"{os.getpid()} ECHO PROCESS - Sending message: {data}")
                comms_manager.cansend(iface, True, int(data), bytes([0] * 8))
                with open(_SMM_FILE, "w") as f:
                    f.write('')
                printdb(f"{os.getpid()} ECHO PROCESS - Sent message: {data}")


@pytest.mark.skipif(is_testing_on_jetson(), reason="file system locking is too slow on Jetson Nano")
def test_single_message_mode(vcan_iface: str) -> None:
    """Test single message mode with multiple threads sending messages to multiple motors.
    
    Creates a new process to echo back messages sent to the vCAN interface. That echo process reads from a file to
    get it's commands about when to send what messages back, and that file is locked with a file lock.

    We create multiple threads, each sending messages to one of various motors (with overlap). Each thread can acquire
    it's "motor lock" to send a message to the motor. Then, the lock is released to any other threads (including
    itself again) can re-acquire and attempt to send another message. If we are still waiting for a response, then
    that attempt should fail. If the current thread is the one that sent the original message, then it will attempt to
    send another, it should fail, and will subsequently send a file-lock command to the echo process to send the
    expected response back to the vCAN interface.

    This is ~incredibly~ slow due to the file system locking. I'd like to speed it up, but I'm not sure about the best
    way to go about it. We have to do something 'external' for communication (IE: we can't just rely on locks within
    the main process to ensure atomicity). Probably some better IPC we could do with multiprocessing, but it's not
    important enough to spend time on right now.
    """
    iface = vcan_iface
    with open(_SMM_FILE, "w") as f:
        f.write('')
    
    n_threads = 5 if is_slow_test_system() else 10  # Number of threads to send messages within this process
    n_motors = 3  # Number of motors to send messages to
    # Total number of messages to send. Must be small since we are interacting with file system
    n_messages = 10 if is_slow_test_system() else 20

    mp.get_context(MP_CONTEXT_METHOD).Process(target=_single_message_mode_echo_process, args=(iface,)).start()

    thread_results = [None] * n_threads
    locks = [threading.Lock() for _ in range(n_motors)]
    curr_ids = [-1] * n_motors
    sent_counts = [0] * n_motors

    cm = get_comms_manager().reset()
    assert cm.is_running()

    # Set up the comms manager to check for expected messages
    def msg_checker(result: CanSocketResult) -> MsgUIDType:
        printdb(f"{os.getpid()} MSG CHECKER - Got message: {result.can_id_no_flags} - {result.socket_name}")
        return MsgUIDType(result.can_id_no_flags)
    
    cm.add_endpoint([iface])
    cm.register_single_msg_checker(iface, msg_checker)
    cm.set_single_message_mode(True)

    def thread_func(thread_id: int, motor_id: int) -> None:
        """Wraps _thread_func_inner to handle errors and return the result."""
        printdb(f"{os.getpid()} THREAD {thread_id} - starting with motor_id: {motor_id}")
        
        id_str = f"{os.getpid()}  THREAD {thread_id}"
        try:
            thread_results[thread_id] = _thread_func_inner(thread_id, id_str, motor_id)
        except Exception as e:
            import traceback
            thread_results[thread_id] = f"{id_str} - error: {e}\n{traceback.format_exc()}"
        
        printdb(f"{id_str} - thread_func_inner returned: {thread_results[thread_id]}")
    
    def _thread_func_inner(thread_id: int, id_str: str, motor_id: int) -> str:
        """Sends messages to vCAN interface and waits for responses."""
        t = default_timer()
        while default_timer() - t < MP_RUN_TIME:
            with locks[motor_id]:
                if sent_counts[motor_id] >= n_messages:
                    break
                printdb(f"{id_str} - acquired lock with curr_id: {motor_id}-{curr_ids[motor_id]}")
                
                # We are already sending a message
                if curr_ids[motor_id] != -1:
                    printdb(f"{id_str} - pending message error")

                    # Check to make sure we can't send another one until we get a response back
                    try:
                        cm.cansend(iface, True, _NOT_MID, bytes([0] * 8), MsgUIDType(motor_id))
                        return "Did not raise PendingReceiveMessageError"
                    except PendingReceiveMessageError:
                        pass

                    # If we are the thread that sent the message, we can send the echo command to the echo process,
                    # and wait for the response back.
                    if curr_ids[motor_id] == thread_id:
                        while True:
                            with FileLock(_SMM_LOCK, timeout=MP_RUN_TIME - (default_timer() - t), mode=0o666):
                                # Make sure another thread hasn't already sent an echo command
                                with open(_SMM_FILE, "r") as f:
                                    if f.read() != '':
                                        continue
                                
                                printdb(f"{id_str} - sending echo command {motor_id}")
                                with open(_SMM_FILE, "w") as f:
                                    f.write(f"{motor_id}")
                                    break
                    
                        socket_idx = cm._name_to_ep[iface].socket_idx
                        while MsgUIDType(motor_id) in cm._pending_msgs[socket_idx] and default_timer() - t < MP_RUN_TIME:
                            time.sleep(0.0001)
                        if default_timer() - t >= MP_RUN_TIME:
                            return "Thread timed out waiting for message to be received"
                        
                        printdb(f"{id_str} - message received for {motor_id}")
                        curr_ids[motor_id] = -1
                        time.sleep(0.001)  # Sleep a bit so other threads can send messages

                # We are not currently sending a message. Send it and update the current id and number of sent messages.
                else:
                    printdb(f"{id_str} - sending message: {motor_id}, #{sent_counts[motor_id]}")
                    cm.cansend(iface, True, _NOT_MID, bytes([0] * 8), MsgUIDType(motor_id))
                    curr_ids[motor_id] = thread_id
                    sent_counts[motor_id] += 1
                
                printdb(f"{id_str} - released lock with curr_id: {motor_id}-{curr_ids[motor_id]}")
        
        return "" if (default_timer() - t < MP_RUN_TIME) else "Thread timed out"
    
    # Create an join all the worker threads
    threads = [threading.Thread(target=thread_func, args=(i, i % n_motors)) for i in range(n_threads)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    
    # Kill the echo process since we're done sending messages
    with FileLock(_SMM_LOCK, timeout=MP_RUN_TIME, mode=0o666):
        with open(_SMM_FILE, "w") as f:
            f.write('kill')

    # Make sure no threads raised an error
    for i, thread in enumerate(threads):
        assert thread_results[i] == "", f"Thread {i} returned an error: {thread_results[i]}"
    

def test_single_message_mode_errors(vcan_iface: str) -> None:
    comms_manager = get_comms_manager().reset()
    comms_manager.set_single_message_mode(True)
    comms_manager.add_endpoint([vcan_iface])

    with pytest.raises(MissingMsgUIDError):
        comms_manager.cansend(vcan_iface, True, 0, bytes([0] * 8), uid=None)
    with pytest.raises(TypeError):
        comms_manager.cansend(vcan_iface, True, 0, bytes([0] * 8), uid=1)


class _CanopenTestState:
    test_dict: dict[int, Any] = {
        0x01: 34,
        0x02: 17.4,
        0x03: -55,
        0x1734: [1, 2, 334],
    }

    data_types: dict[int, NpDtype] = {
        0x01: np.int32,
        0x02: np.float32,
        0x03: np.int16,
        0x1734: [np.uint8, np.uint8, np.uint16],
    }

    def __init__(self, vcan_iface: str) -> None:
        self.msgs: list[CanSocketResult] = []

        def _callback(result: CanSocketResult) -> None:
            self.msgs.append(result)

        self.comms_manager = initialize_comms_manager(COMMS_MANAGER_CONFIG)
        self.comms_manager.add_endpoint([vcan_iface], type="can")
        self.comms_manager.add_callback(_callback)
    
    @classmethod
    def _get_obj_dict(cls) -> ObjectDictionary:
        obj_dict = ObjectDictionary()
        for k in cls.test_dict.keys():
            if isinstance(cls.test_dict[k], list):
                arr = ODArray(f"arr_{k}", k)
                for sidx, _ in enumerate(cls.test_dict[k]):
                    arr.add_member(ODVariable(f"value_{k}_{sidx}", k, sidx))
                obj_dict.add_object(arr)
            else:
                obj_dict.add_object(ODVariable(f"value_{k}", k))
        return obj_dict


_CANOPEN_TEST_STATE: Optional[_CanopenTestState] = None


def _obj_dict_resp_thread(vcan_iface: str, node_id: int) -> None:
    """Thread that waits for canopen read/write commands and sends the response back."""
    global _CANOPEN_TEST_STATE
    if _CANOPEN_TEST_STATE is None:
        _CANOPEN_TEST_STATE = _CanopenTestState(vcan_iface)

    for msg in _CANOPEN_TEST_STATE.msgs:
        if msg.is_extended_can():
            raise RuntimeError(f"Got extended CAN message: {msg}")
        if msg.can_id_no_flags != 0x600 + node_id:
            raise RuntimeError(f"Got unexpected CAN message (bad node_id): {msg}")
        
        if msg.data[0] == 0x40:  # Initiate upload request
            index, subindex = np.frombuffer(msg.data[1:3], dtype=np.uint16)[0], msg.data[3]

            if index not in _CANOPEN_TEST_STATE.test_dict:
                raise RuntimeError(f"Got unexpected index: {index}")

            data_type, resp_data = _CANOPEN_TEST_STATE.data_types[index], _CANOPEN_TEST_STATE.test_dict[index]

            if isinstance(data_type, list):
                data_type, resp_data = data_type[subindex], resp_data[subindex]
            
            dbytes = np.array([resp_data], dtype=data_type).tobytes()
            if len(dbytes) < 4:
                dbytes = dbytes.ljust(4, b'\0')
            resp = bytes([0x43]) + np.array([index], dtype=np.uint16).tobytes() + bytes([subindex]) + dbytes
            get_comms_manager().cansend(vcan_iface, False, 0x580 + node_id, resp)
        else:
            raise RuntimeError(f"Got unexpected CAN message (bad data): {msg}")
    
    _CANOPEN_TEST_STATE.msgs.clear()


def test_canopen_network(vcan_iface: str):
    comms_manager = get_comms_manager().reset()
    comms_manager.add_endpoint([vcan_iface], type="canopen")

    node_id = 7
    comms_manager.add_canopen_node(vcan_iface, node_id, _CanopenTestState._get_obj_dict())
    thread = FeatherSubProcess(step_target=_obj_dict_resp_thread, args=(vcan_iface, node_id), run_once=False, start_method=MP_CONTEXT_METHOD).start()

    time.sleep(0.3)

    def _check_result(result: Any, expected: Any, type: NpDtype) -> None:
        if not issubclass(type, np.integer):
            assert np.frombuffer(result, dtype=type)[0] == pytest.approx(expected, rel=1e-6)
        else:
            assert np.frombuffer(result, dtype=type)[0] == expected

    def _assert_reads() -> None:
        """Go through all values in test dictionary and assert they are read back correctly."""
        for idx, val in _CanopenTestState.test_dict.items():
            if isinstance(val, list):
                for sidx, sval in enumerate(val):
                    result = comms_manager.canopen_read_await(vcan_iface, node_id, idx, sidx)
                    _check_result(result, sval, _CanopenTestState.data_types[idx][sidx])
            else:
                result = comms_manager.canopen_read_await(vcan_iface, node_id, idx)
                _check_result(result, val, _CanopenTestState.data_types[idx])

    try:
        _assert_reads()
    finally:  # Raise the thread error first if it exists
        thread.reraise_error(allow_no_error=True)
    

def test_thread_safety():
    # NOTE: might not actually do this if we don't care about thread safety
    # Multiple threads all sending/receiving messages
    # Changing callbacks while running and sending messages
    pass
