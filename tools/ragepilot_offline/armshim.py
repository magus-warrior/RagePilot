"""Local-only stand-ins for the device's ARM extension modules (x86 test host)."""
import importlib.abc, importlib.machinery, sys, types
from unittest import mock

class FakeParams:
  store = {}
  def __init__(self, *a, **k): pass
  def get(self, key, block=False, encoding=None):
    v = self.store.get(key)
    return v.decode(encoding) if v is not None and encoding else v
  def get_bool(self, key, block=False): return self.store.get(key) == b"1"
  def get_int(self, key, block=False, default=0):
    try: return int(self.store.get(key))
    except Exception: return default
  def get_float(self, key, block=False, default=0.):
    try: return float(self.store.get(key))
    except Exception: return default
  def put(self, key, value): self.store[key] = value.encode() if isinstance(value, str) else value
  put_nonblocking = put
  def put_bool(self, key, value): self.store[key] = b"1" if value else b"0"
  put_bool_nonblocking = put_bool
  def put_int(self, key, value): self.store[key] = str(int(value)).encode()
  put_int_nonblocking = put_int
  def put_float(self, key, value): self.store[key] = str(float(value)).encode()
  put_float_nonblocking = put_float
  def remove(self, key): self.store.pop(key, None)
  def check_key(self, key): return True
  def clear_all(self, *a): self.store.clear()
  def all_keys(self): return list(self.store)
  def get_param_path(self, key=""): return "/tmp/params/" + key

class Loader(importlib.abc.Loader):
  def create_module(self, spec):
    m = mock.MagicMock(name=spec.name)
    m.__name__, m.__spec__, m.__loader__, m.__path__ = spec.name, spec, self, []
    if spec.name.endswith("params_pyx"):
      m.Params = FakeParams
      m.ParamKeyType = types.SimpleNamespace(PERSISTENT=1, CLEAR_ON_MANAGER_START=2, CLEAR_ON_ONROAD_TRANSITION=4,
                                             CLEAR_ON_OFFROAD_TRANSITION=8, DEVELOPMENT_ONLY=16, ALL=0xFFFFFFFF)
      m.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
    return m
  def exec_module(self, module): pass

class Finder(importlib.abc.MetaPathFinder):
  NAMES = ("_pyx", "crcmod", ".transformations.transformations", "pandad_api_impl")
  def find_spec(self, name, path, target=None):
    if name.endswith(self.NAMES):
      return importlib.machinery.ModuleSpec(name, Loader())
sys.meta_path.insert(0, Finder())
