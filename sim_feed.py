"""The aircraft's place straight from MSFS, every frame the simulator draws.

vASW itself asks for the position only every couple of seconds, which is plenty for
a map but makes a zoomed-in camera jump. The IR camera's program uses this instead.
It only listens: nothing in the simulator is changed.
"""
import os
import time
from ctypes import POINTER, byref, c_char_p, c_double, c_float, cast
from ctypes.wintypes import DWORD, HANDLE
from threading import Thread

VALUES = (
    (b"PLANE LATITUDE", b"degrees"), (b"PLANE LONGITUDE", b"degrees"), (b"PLANE ALTITUDE", b"meters"),
    (b"VELOCITY WORLD X", b"meters per second"), (b"VELOCITY WORLD Z", b"meters per second"), (b"VELOCITY WORLD Y", b"meters per second"),
)
RETRY_SECONDS = 5.0


class SimFeed:
    """newest: (time, lat, lon, metres up, m/s east, m/s north, m/s up), or None."""

    def __init__(self):
        self.newest = None
        self.wanted = False  # set once vASW says the camera is on the aircraft in MSFS
        self.stop = False
        Thread(target=self._run, daemon=True).start()

    def _run(self):
        while not self.stop:
            if self.wanted:
                try:
                    self._listen()
                except Exception as exc:  # no simulator, or no SimConnect here: vASW's own reports are used
                    print(f"IR camera: no direct link to MSFS ({exc})")
                    self.newest = None
            time.sleep(RETRY_SECONDS if self.wanted else 0.2)

    def _listen(self):
        from SimConnect import Attributes, Enum as kinds
        dll, link = Attributes.SimConnectDll(os.path.join(os.path.dirname(os.path.abspath(Attributes.__file__)), "SimConnect.dll")), HANDLE()
        dll.Open(byref(link), b"vASW IR camera", None, 0, None, 0)
        # Plain numbers for the ids: the wrapper's own id lists start out empty.
        add, ask = dll.AddToDataDefinition, dll.RequestDataOnSimObject
        add.argtypes = [HANDLE, DWORD, c_char_p, c_char_p, DWORD, c_float, DWORD]
        ask.argtypes = [HANDLE] + [DWORD] * 8
        for name, unit in VALUES:
            add(link, 1, name, unit, int(kinds.SIMCONNECT_DATATYPE.SIMCONNECT_DATATYPE_FLOAT64), 0, 0xFFFFFFFF)
        ask(link, 1, 1, 0, int(kinds.SIMCONNECT_PERIOD.SIMCONNECT_PERIOD_VISUAL_FRAME), 0, 0, 0, 0)
        closed = []

        def heard(message, size, context):
            kind = message.contents.dwID
            if kind == kinds.SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_SIMOBJECT_DATA:
                body = cast(message, POINTER(kinds.SIMCONNECT_RECV_SIMOBJECT_DATA)).contents
                self.newest = (time.time(), *cast(body.dwData, POINTER(c_double * len(VALUES))).contents)
            elif kind == kinds.SIMCONNECT_RECV_ID.SIMCONNECT_RECV_ID_QUIT:
                closed.append(True)

        handler = dll.DispatchProc(heard)
        try:
            while not closed and not self.stop and self.wanted:
                dll.CallDispatch(link, handler, None)
                time.sleep(0.003)
        finally:
            self.newest = None
            dll.Close(link)
