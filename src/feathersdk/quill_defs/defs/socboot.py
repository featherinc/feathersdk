"""Quill definitions for the RP2040 SOC-bridge CAN bootloader.

Classic CAN frames are 8 bytes, so this is the Teensy bootloader's state machine
(Active, Backup, staging, CRC, attempt limit) packed into one CAN ID. The host
script and the firmware both include the generated header.
"""
from quill import UINT8, UINT16, UINT32, UINT64, QuillArray, QuillConstant, QuillEnum, QuillPackedStruct


SOCBOOT_CAN_ID = QuillConstant("SOCBOOT_CAN_ID", UINT16, 0x610, use_macro=True)
"""Standard CAN ID shared by bootloader commands and responses. Not the SOC bridge ID."""


SOC_BOOT_META_MAGIC = QuillConstant("SOC_BOOT_META_MAGIC", UINT32, 0x534F4342, use_macro=True)
"""Magic in ``SocBootMeta``. ``0x534F4342`` ('SOCB') marks a real record."""


SOC_MAX_IMAGE_ATTEMPTS = QuillConstant("SOC_MAX_IMAGE_ATTEMPTS", UINT32, 3, use_macro=True)
"""Launches of Active or Backup allowed before that image is treated as failed."""


SOC_WATCHDOG_TIMEOUT_MS = QuillConstant("SOC_WATCHDOG_TIMEOUT_MS", UINT32, 8000, use_macro=True)
"""Watchdog period armed before an image is launched. The image must pet it."""


SOC_CAN_POLL_TIMEOUT_MS = QuillConstant("SOC_CAN_POLL_TIMEOUT_MS", UINT32, 3000, use_macro=True)
"""How long boot_pet allows since the last CAN poll. Shorter than the watchdog, so a loop that pets but never reads CAN is reset by the pet."""


_LAST_BOOT_MSG_LEN = 64

SOC_LAST_BOOT_MSG_LEN = QuillConstant("SOC_LAST_BOOT_MSG_LEN", UINT32, _LAST_BOOT_MSG_LEN, use_macro=True)
"""Length of ``SocBootMeta.last_boot_msg``, including the terminating NUL."""


class SocBootState(QuillEnum):
    """Which image to launch, or stay in the bootloader. Stored in flash across reboots."""
    _DATA_TYPE = UINT32

    BootActive = 0
    """Launch the Active image."""
    BootBackup = 1
    """Launch the Backup image."""
    AwaitFlash = 2
    """Stay in the bootloader and wait for a new image."""


class SocBootOpcode(QuillEnum):
    """Opcode byte of a CAN command or response."""
    _DATA_TYPE = UINT8

    RespError = 0
    """Error response. The status byte is the ``SocBootStatus`` code."""
    RespAck = 1
    """The command completed."""
    GetBootState = 2
    """Read the stored boot state."""
    RespBootState = 3
    """Response carrying the boot state."""
    RebootInto = 4
    """Store a boot state and reboot."""
    FlashInfo = 5
    """Start a flash. Two frames: size, then CRC."""
    FlashData = 6
    """One ordered chunk of image bytes."""
    FlashEnd = 7
    """CRC-check the staged image, copy it into the requested slot, and commit metadata."""
    GetBootMeta = 8
    """Read 4 bytes of ``SocBootMeta`` at a byte offset."""
    RespBootMeta = 9
    """Response carrying 4 metadata bytes."""
    ResetBootMeta = 10
    """Replace the boot record with a fresh AwaitFlash record and reboot."""


class SocBootStatus(QuillEnum):
    """Status byte. Commands use ``CmdSent``. Responses use ``Ok`` or an error code."""
    _DATA_TYPE = UINT8

    CmdSent = 0
    """This frame is a command. Responses are never zero, so a TX echo is ignored."""
    Ok = 1
    """The command completed."""
    BadDlc = 2
    """The frame is shorter than this opcode requires."""
    BadOpcode = 3
    """The opcode is not a command this program accepts."""
    BadState = 4
    """The boot state is not one this command can use."""
    BadSize = 5
    """The image length is outside the slot, or the chunk runs past it."""
    BadOffset = 6
    """The chunk does not continue at the next unwritten byte."""
    Already = 7
    """This chunk is already stored. The host advances; nothing was written again."""
    Incomplete = 8
    """FlashEnd arrived before every image byte was stored."""
    BadCrc = 9
    """The stored bytes do not match the CRC from FlashInfo."""
    BadImage = 10
    """The image has no launchable vector table or is missing the firmware marker."""
    FlashFail = 11
    """A flash erase, program, or metadata commit did not verify."""
    NotInBootloader = 12
    """The application is running. Reboot into AwaitFlash before flashing."""
    NoSession = 13
    """FlashData or FlashEnd arrived with no open FlashInfo session."""
    BadSeq = 14
    """FlashInfo sequence byte was not 0 or 1, or part 1 arrived before part 0."""


class SocBootMeta(QuillPackedStruct):
    """Boot record stored in flash. Survives reboots.

    Two sectors hold a copy of this struct. The valid copy with the greater
    sequence is current, so a power loss while writing one sector leaves the
    other intact. ``meta_crc`` covers every byte before it and stays last.
    A version is ``0xAAAABBBBCCCCDDDD``: major, minor, micro, and revision.
    """
    magic = UINT32
    """``SOC_BOOT_META_MAGIC`` when the sector holds a real record."""
    seq = UINT32
    """Increments on every commit. The newer valid sector wins."""
    bootloader_version = UINT64
    """Bootloader version, ``0xAAAABBBBCCCCDDDD``."""
    active_version = UINT64
    """Active image version, ``0xAAAABBBBCCCCDDDD``. Zero until a flasher sets one."""
    active_size = UINT32
    """Size of the Active image in bytes."""
    active_crc = UINT32
    """CRC-32 of the Active image. Same value as Python ``binascii.crc32``."""
    active_attempts = UINT32
    """Watchdog resets while Active was the selected image."""
    backup_version = UINT64
    """Backup image version, ``0xAAAABBBBCCCCDDDD``."""
    backup_size = UINT32
    """Size of the Backup image in bytes."""
    backup_crc = UINT32
    """CRC-32 of the Backup image. Same value as Python ``binascii.crc32``."""
    backup_attempts = UINT32
    """Watchdog resets while Backup was the selected image."""
    boot_state = SocBootState()
    """State applied on the next reset."""
    last_boot_msg = QuillArray("last_boot_msg", UINT8, _LAST_BOOT_MSG_LEN)
    """Last boot message. ASCII, NUL terminated, zero padded."""
    meta_crc = UINT32
    """CRC-32 of every byte before this field."""
