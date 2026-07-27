"""I2C communication functions."""
from smbus2 import SMBus, i2c_msg


def i2c_write(bus: SMBus, addr: int, data: list[int]) -> None:
    """Write data to I2C device.
    
    Args:
        bus: SMBus instance
        addr: I2C device address
        data: Data bytes to write
    """
    bus.i2c_rdwr(i2c_msg.write(addr, data))

def i2c_read(bus: SMBus, addr: int, reg: int, length: int) -> list[int]:
    """Read data from I2C device register.
    
    Args:
        bus: SMBus instance
        addr: I2C device address
        reg: Register address to read from
        length: Number of bytes to read
    """
    write = i2c_msg.write(addr, [reg])
    read = i2c_msg.read(addr, length)
    bus.i2c_rdwr(write, read)
    return list(read)