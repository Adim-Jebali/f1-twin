"""Enveloppe Python (ctypes) de libf1_gym : même modèle dynamique et même MPC que le jumeau C++."""
import ctypes as C
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
LIB = ROOT / "build/f1_control/libf1_gym.so"
RACELINE = ROOT / "src/f1_track/data/raceline_mintime_speedfit96.csv"
PARAMS = ROOT / "src/f1_dynamics/config/f1_monza_speedfit.yaml"


def vehicle_params(path=PARAMS):
    P = yaml.safe_load(open(path))["f1_dynamics"]["ros__parameters"]
    return [P["tyre"]["mu"], P["aero"]["cla"], P["aero"]["cda"], P["powertrain"]["power_max"],
            P["powertrain"]["brake_scale"], P["tyre"]["traction_scale"]]


class F1Env:
    obs_dim = 36
    act_dim = 2

    def __init__(self, raceline=RACELINE, params=None):
        self.lib = C.CDLL(str(LIB))
        L = self.lib
        L.f1g_create.restype = C.c_void_p
        L.f1g_create.argtypes = [C.c_char_p, C.POINTER(C.c_double)]
        L.f1g_destroy.argtypes = [C.c_void_p]
        L.f1g_reset.argtypes = [C.c_void_p, C.c_uint, C.c_double, C.c_double, C.c_double, C.c_double]
        L.f1g_obs.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
        L.f1g_expert.argtypes = [C.c_void_p, C.POINTER(C.c_float)]
        L.f1g_step.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.POINTER(C.c_float), C.POINTER(C.c_double)]
        L.f1g_step.restype = C.c_int
        p = (C.c_double * 6)(*(params or vehicle_params()))
        self.h = L.f1g_create(str(raceline).encode(), p)
        assert L.f1g_obs_dim() == self.obs_dim
        self._o = (C.c_float * self.obs_dim)()
        self._a = (C.c_float * 2)()
        self._r = C.c_float()
        self._i = (C.c_double * 5)()

    def reset(self, seed=0, s0=-1.0, speed_scale=1.0, ey0=0.0, epsi0=0.0):
        self.lib.f1g_reset(self.h, seed, s0, speed_scale, ey0, epsi0)
        return self.obs()

    def obs(self):
        self.lib.f1g_obs(self.h, self._o)
        return np.frombuffer(self._o, np.float32).copy()

    def expert(self):
        self.lib.f1g_expert(self.h, self._a)
        return np.frombuffer(self._a, np.float32).copy()

    def step(self, a):
        self._a[0], self._a[1] = float(a[0]), float(a[1])
        done = self.lib.f1g_step(self.h, self._a, C.byref(self._r), self._i)
        info = dict(progress=self._i[0], ey=self._i[1], v=self._i[2], t=self._i[3], lap_time=self._i[4])
        return self.obs(), self._r.value, bool(done), info

    def __del__(self):
        if getattr(self, "h", None):
            self.lib.f1g_destroy(self.h)
