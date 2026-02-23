import ctypes
import os
import threading
from pathlib import Path

import can

"""
Waveshare USB-CAN-FD-B wrapper using the VCI API from
https://files.waveshare.com/wiki/USB-CAN-FD/Driver/driver_en.zip
"""

class _VCIInitConfig(ctypes.Structure):
    _fields_ = [
        ('AccCode', ctypes.c_uint32),
        ('AccMask', ctypes.c_uint32),
        ('Reserved', ctypes.c_uint32),
        ('Filter', ctypes.c_ubyte),
        ('Timing0', ctypes.c_ubyte),
        ('Timing1', ctypes.c_ubyte),
        ('Mode', ctypes.c_ubyte),
    ]


class _VCICanObj(ctypes.Structure):
    _fields_ = [
        ('ID', ctypes.c_uint32),
        ('TimeStamp', ctypes.c_uint32),
        ('TimeFlag', ctypes.c_ubyte),
        ('SendType', ctypes.c_ubyte),
        ('RemoteFlag', ctypes.c_ubyte),
        ('ExternFlag', ctypes.c_ubyte),
        ('DataLen', ctypes.c_ubyte),
        ('Data', ctypes.c_ubyte * 8),
        ('Reserved', ctypes.c_ubyte * 3),
    ]


def _load_waveshare_dll(dll_path):
    dll = ctypes.WinDLL(str(dll_path))
    dll.VCI_OpenDevice.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    dll.VCI_OpenDevice.restype = ctypes.c_uint32
    dll.VCI_CloseDevice.argtypes = [ctypes.c_uint32, ctypes.c_uint32]
    dll.VCI_CloseDevice.restype = ctypes.c_uint32
    dll.VCI_SetReference.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_void_p]
    dll.VCI_SetReference.restype = ctypes.c_uint32
    dll.VCI_InitCAN.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(_VCIInitConfig)]
    dll.VCI_InitCAN.restype = ctypes.c_uint32
    dll.VCI_StartCAN.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    dll.VCI_StartCAN.restype = ctypes.c_uint32
    dll.VCI_ResetCAN.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32]
    dll.VCI_ResetCAN.restype = ctypes.c_uint32
    dll.VCI_Transmit.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(_VCICanObj), ctypes.c_uint32]
    dll.VCI_Transmit.restype = ctypes.c_uint32
    dll.VCI_Receive.argtypes = [ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(_VCICanObj), ctypes.c_uint32, ctypes.c_int]
    dll.VCI_Receive.restype = ctypes.c_uint32
    return dll


def _vci_baud_code_from_bitrate(bitrate):
    mapping = {
        1000000: 0x060003,
        800000: 0x060004,
        500000: 0x060007,
        250000: 0x1C0008,
        125000: 0x1C0011,
        100000: 0x160023,
        50000: 0x1C002C,
        20000: 0x1600B3,
        10000: 0x1C00E0,
        5000: 0x1C01C1,
    }
    if bitrate not in mapping:
        raise ValueError(f'unsupported waveshare bitrate={bitrate}, supported={sorted(mapping)}')
    return mapping[bitrate]


class _SharedDevice:
    def __init__(self, dll, device_type, device_index):
        self.dll = dll
        self.device_type = int(device_type)
        self.device_index = int(device_index)
        self.ref_count = 0
        self.open_channels = set()
        self.lock = threading.Lock()


_REGISTRY_LOCK = threading.Lock()
_DEVICE_REGISTRY = {}


def _device_key(dll_path, device_type, device_index):
    return (str(Path(dll_path).resolve()).lower(), int(device_type), int(device_index))


def _acquire_shared_device(dll_path, device_type, device_index):
    key = _device_key(dll_path, device_type, device_index)
    with _REGISTRY_LOCK:
        shared = _DEVICE_REGISTRY.get(key)
        if shared is None:
            if hasattr(os, 'add_dll_directory'):
                os.add_dll_directory(str(Path(dll_path).parent))
            dll = _load_waveshare_dll(dll_path)
            ret = dll.VCI_OpenDevice(int(device_type), int(device_index), 0)
            if ret != 1:
                raise RuntimeError(f'VCI_OpenDevice failed, return={ret}')
            shared = _SharedDevice(dll=dll, device_type=device_type, device_index=device_index)
            _DEVICE_REGISTRY[key] = shared
        shared.ref_count += 1
        return key, shared


def _release_shared_device(key):
    with _REGISTRY_LOCK:
        shared = _DEVICE_REGISTRY.get(key)
        if shared is None:
            return
        shared.ref_count -= 1
        if shared.ref_count > 0:
            return
        try:
            shared.dll.VCI_CloseDevice(shared.device_type, shared.device_index)
        finally:
            _DEVICE_REGISTRY.pop(key, None)


class WaveshareCAN:
    """Waveshare USB-CAN-FD-B wrapper with shared device-handle and per-channel sessions."""

    def __init__(self,
                 dll_path='wavesare/ControlCANFD.dll',
                 device_type=41,
                 device_index=0,
                 can_index=0,
                 bitrate=1000000):
        self.dll_path = str(dll_path)
        self.device_type = int(device_type)
        self.device_index = int(device_index)
        self.can_index = int(can_index)
        self.bitrate = int(bitrate)
        self._registry_key = None
        self._shared = None
        self._is_open = False

    def _resolve_dll_path(self):
        p = Path(self.dll_path).expanduser()
        if p.is_absolute():
            return p

        candidates = [
            (Path.cwd() / p).resolve(),
            (Path(__file__).resolve().parent / p).resolve(),
            (Path(__file__).resolve().parent.parent / p).resolve(),
        ]
        for candidate in candidates:
            if candidate.exists():
                return candidate
        return candidates[0]

    def open(self):
        if self._is_open:
            return self

        dll_path = self._resolve_dll_path()
        if not dll_path.exists():
            raise FileNotFoundError(f'Waveshare DLL not found: {dll_path}')

        key, shared = _acquire_shared_device(dll_path, self.device_type, self.device_index)
        try:
            with shared.lock:
                if self.can_index in shared.open_channels:
                    raise RuntimeError(
                        f'CAN channel {self.can_index} already opened for device '
                        f'type={self.device_type}, index={self.device_index}'
                    )

                baud_code = ctypes.c_uint32(_vci_baud_code_from_bitrate(self.bitrate))
                ret = shared.dll.VCI_SetReference(self.device_type, self.device_index, self.can_index, 0, ctypes.byref(baud_code))
                if ret != 1:
                    raise RuntimeError(f'VCI_SetReference(baud) failed, return={ret}')

                cfg = _VCIInitConfig(
                    AccCode=0,
                    AccMask=0xFFFFFFFF,
                    Reserved=0,
                    Filter=0,
                    Timing0=0,
                    Timing1=0,
                    Mode=0,
                )
                ret = shared.dll.VCI_InitCAN(self.device_type, self.device_index, self.can_index, ctypes.byref(cfg))
                if ret != 1:
                    raise RuntimeError(f'VCI_InitCAN failed, return={ret}')

                ret = shared.dll.VCI_StartCAN(self.device_type, self.device_index, self.can_index)
                if ret != 1:
                    raise RuntimeError(f'VCI_StartCAN failed, return={ret}')

                shared.open_channels.add(self.can_index)
        except Exception:
            _release_shared_device(key)
            raise

        self._registry_key = key
        self._shared = shared
        self._is_open = True
        return self

    def close(self):
        if not self._is_open or self._shared is None:
            return

        try:
            with self._shared.lock:
                self._shared.dll.VCI_ResetCAN(self.device_type, self.device_index, self.can_index)
                self._shared.open_channels.discard(self.can_index)
        finally:
            _release_shared_device(self._registry_key)
            self._registry_key = None
            self._shared = None
            self._is_open = False

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    @property
    def is_open(self):
        return self._is_open

    def send(self, msg):
        if not self._is_open or self._shared is None:
            raise RuntimeError('WaveshareCAN is not open')
        if len(msg.data) > 8:
            raise ValueError(f'VCI only supports classic CAN payload <=8 bytes, got {len(msg.data)}')

        tx = _VCICanObj()
        tx.ID = int(msg.arbitration_id)
        tx.TimeStamp = 0
        tx.TimeFlag = 0
        tx.SendType = 0
        tx.RemoteFlag = 1 if getattr(msg, 'is_remote_frame', False) else 0
        tx.ExternFlag = 1 if msg.is_extended_id else 0
        tx.DataLen = len(msg.data)
        for i in range(min(8, len(msg.data))):
            tx.Data[i] = int(msg.data[i])
        for i in range(len(msg.data), 8):
            tx.Data[i] = 0

        n = self._shared.dll.VCI_Transmit(self.device_type, self.device_index, self.can_index, ctypes.byref(tx), 1)
        if n != 1:
            raise RuntimeError(f'VCI_Transmit failed, return={n}')

    def recv(self, timeout=0.02):
        if not self._is_open or self._shared is None:
            raise RuntimeError('WaveshareCAN is not open')
        wait_ms = int(max(0.0, float(timeout)) * 1000.0)
        rx = _VCICanObj()
        n = self._shared.dll.VCI_Receive(self.device_type, self.device_index, self.can_index, ctypes.byref(rx), 1, wait_ms)
        if n <= 0:
            return None
        data = bytes(rx.Data[:rx.DataLen])
        return can.Message(
            arbitration_id=int(rx.ID),
            data=data,
            is_extended_id=bool(rx.ExternFlag),
            is_remote_frame=bool(rx.RemoteFlag),
        )
