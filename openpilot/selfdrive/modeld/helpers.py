import json
import os
import sys
import time
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import (
  CHESTNUT_USB_PRODUCT,
  PRIMARY_USB_CONTROLLER,
  USB_DEVICES_PATH,
  controller,
  is_chestnut_usb_id,
  read,
  read_int,
  usb_devices,
)

MODELS_DIR = Path(__file__).resolve().parent / 'models'
TURZX_USB_VENDOR_ID = 0x1CBE


class NonChestnutUsbError(RuntimeError):
  pass


def model_path(name: str, chestnut: bool = False):
  prefix = 'big_' if chestnut else ''
  return MODELS_DIR / f'{prefix}{name}_tinygrad.safetensors'

def load_model(name: str, chestnut: bool = False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM:IR3' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_artifact, retarget
    artifact = load_artifact(model_path(name, chestnut))
    if chestnut:
      retarget(artifact['run'])
    return artifact

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def non_chestnut_usb_present() -> bool:
  """Return True if a non-Chestnut USB peripheral (e.g. TURZX USB monitor) is attached."""
  for d in usb_devices():
    try:
      vid = read_int(d / "idVendor", 16)
      pid = read_int(d / "idProduct", 16)
      bclass = read(d / "bDeviceClass")
      if vid == 0 or vid == 0x1D6B or bclass == "09":
        continue
      if is_chestnut_usb_id(vid, pid, include_bootloader=True):
        continue
      ctrl = controller(d)
      if vid == TURZX_USB_VENDOR_ID or (ctrl is not None and ctrl.name == PRIMARY_USB_CONTROLLER):
        return True
    except Exception:
      pass
  return False

def external_hud_usb_enabled() -> bool:
  conf_dir = os.environ.get('NTUNE_CONF_PATH', '/data/ntune/')
  try:
    with open(os.path.join(conf_dir, 'hud_turzx.json'), 'r', encoding='utf-8') as f:
      cfg = json.load(f)
    return isinstance(cfg, dict) and bool(cfg.get('enabled'))
  except Exception:
    return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if non_chestnut_usb_present():
      raise NonChestnutUsbError("non-chestnut USB peripheral detected")
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def chestnut_compiled() -> bool:
  path = model_path('driving', chestnut=True)
  # the big model is only built for releases, in a dev checkout it's a git LFS pointer
  return path.is_file() and path.stat().st_size > 1024 and all(
    model_path(f'driving_warp_{size}', chestnut=True).is_file() for size in ('1344x760', '1928x1208'))
