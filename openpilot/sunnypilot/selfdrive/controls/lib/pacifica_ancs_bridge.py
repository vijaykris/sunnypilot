#!/usr/bin/env python3
"""BLE ANCS (Apple Notification Center Service) bridge for comma four.

Zero-touch bridge that listens for live Apple Maps (`com.apple.Maps`) and Google Maps
(`com.google.Maps`) turn-by-turn navigation notifications from a paired iPhone over BLE
(active even while Wireless CarPlay is connected) and POSTs them directly into the
local Pacifica Companion server (`POST /api/nav/maneuver`).

Usage:
  python3 pacifica_ancs_bridge.py --check
  python3 pacifica_ancs_bridge.py --address AA:BB:CC:DD:EE:FF --url http://127.0.0.1:8088
"""

from __future__ import annotations

import argparse
import asyncio
import importlib.util
import json
import shutil
import struct
import urllib.request
from pathlib import Path
from typing import Any

# Standard Apple Notification Center Service (ANCS) UUIDs
ANCS_SERVICE_UUID = "7905f431-b5ce-4e99-a40f-4b1e122d00d0"
ANCS_NOTIFICATION_SOURCE_UUID = "9fbf120d-6301-42d9-8c58-25e699a21dbd"
ANCS_CONTROL_POINT_UUID = "69d1d8f3-45e1-49a8-9821-9bbdfdaad9d9"
ANCS_DATA_SOURCE_UUID = "22eac6e9-24d6-4bb5-be44-b36ace7c7bfb"

# ANCS Commands & Attribute IDs
CMD_GET_NOTIFICATION_ATTRIBUTES = 0
ATTR_APP_IDENTIFIER = 0
ATTR_TITLE = 1
ATTR_SUBTITLE = 2
ATTR_MESSAGE = 3

ALLOWED_NAV_APPS = frozenset({"com.apple.Maps", "com.google.Maps"})
# Fetch attributes for relevant categories (Other=0, Social=4, News=6, Location=9, Entertainment=11)
NAV_CATEGORIES = frozenset({0, 4, 6, 9, 11})


def build_get_notification_attrs_cmd(uid: int) -> bytes:
  """Build ANCS GetNotificationAttributes command requesting AppID, Title, Subtitle, Message."""
  return struct.pack(
    "<BI B BH BH BH",
    CMD_GET_NOTIFICATION_ATTRIBUTES,
    int(uid) & 0xFFFFFFFF,
    ATTR_APP_IDENTIFIER,
    ATTR_TITLE,
    128,
    ATTR_SUBTITLE,
    128,
    ATTR_MESSAGE,
    256,
  )


_REQUIRED_ANCS_ATTRS = frozenset({ATTR_APP_IDENTIFIER, ATTR_TITLE, ATTR_MESSAGE})


def parse_ancs_data_source_packet(buf: bytes) -> dict[str, Any] | None:
  """Decode an ANCS GetNotificationAttributes response once the trailing message attr arrives."""
  if len(buf) < 5 or buf[0] != CMD_GET_NOTIFICATION_ATTRIBUTES:
    return None
  uid = struct.unpack_from("<I", buf, 1)[0]
  idx = 5
  attrs: dict[int, str] = {}
  while idx < len(buf):
    if idx + 3 > len(buf):
      return None
    attr_id = buf[idx]
    length = struct.unpack_from("<H", buf, idx + 1)[0]
    idx += 3
    if idx + length > len(buf):
      return None
    raw_val = buf[idx:idx + length]
    idx += length
    attrs[attr_id] = raw_val.decode("utf-8", errors="replace").strip()
  if not _REQUIRED_ANCS_ATTRS.issubset(attrs):
    return None
  return {
    "uid": uid,
    "app_id": attrs.get(ATTR_APP_IDENTIFIER, ""),
    "title": attrs.get(ATTR_TITLE, ""),
    "subtitle": attrs.get(ATTR_SUBTITLE, ""),
    "message": attrs.get(ATTR_MESSAGE, ""),
  }


def check_ble_environment() -> dict[str, Any]:
  """Probe whether this host (e.g. comma four / AGNOS) has BLE hardware & libraries ready."""
  btctl = shutil.which("bluetoothctl")
  bt_sysfs = Path("/sys/class/bluetooth")
  adapters = sorted(p.name for p in bt_sysfs.iterdir()) if bt_sysfs.is_dir() else []
  has_bleak = importlib.util.find_spec("bleak") is not None
  return {
    "bluetoothctl": btctl,
    "adapters": adapters,
    "bleak_installed": has_bleak,
    "ready": bool(adapters and has_bleak),
  }


def _post_maneuver(companion_url: str, payload: dict[str, Any]) -> None:
  url = companion_url.rstrip("/") + "/api/nav/maneuver"
  req = urllib.request.Request(
    url,
    data=json.dumps(payload).encode("utf-8"),
    headers={"Content-Type": "application/json"},
    method="POST",
  )
  with urllib.request.urlopen(req, timeout=3.0) as resp:
    resp.read()


async def run_bridge(device_addr: str, companion_url: str = "http://127.0.0.1:8088") -> None:
  from bleak import BleakClient  # type: ignore[import-not-found]

  loop = asyncio.get_running_loop()
  pending_buf = bytearray()
  req_lock = asyncio.Lock()
  resp_done = asyncio.Event()
  resp_done.set()

  def _post_bg(payload: dict[str, Any]) -> None:
    try:
      _post_maneuver(companion_url, payload)
    except Exception:
      pass

  async with BleakClient(device_addr) as client:
    def on_data_source(_sender: Any, data: bytearray) -> None:
      pending_buf.extend(data)
      if pending_buf and pending_buf[0] != CMD_GET_NOTIFICATION_ATTRIBUTES:
        pending_buf.clear()
        resp_done.set()
        return
      parsed = parse_ancs_data_source_packet(bytes(pending_buf))
      if parsed is None:
        if len(pending_buf) > 2048:
          pending_buf.clear()
          resp_done.set()
        return
      pending_buf.clear()
      resp_done.set()
      if parsed["app_id"] in ALLOWED_NAV_APPS:
        loop.run_in_executor(None, _post_bg, {
          "app_id": parsed["app_id"],
          "title": parsed["title"],
          "subtitle": parsed["subtitle"],
          "message": parsed["message"],
          "source": "ancs",
        })

    async def on_notification_source(_sender: Any, data: bytearray) -> None:
      if len(data) < 8:
        return
      event_id, _flags, category_id, _cat_count, uid = struct.unpack_from("<BBBBI", data, 0)
      if event_id in (0, 1) and category_id in NAV_CATEGORIES:
        async with req_lock:
          pending_buf.clear()
          resp_done.clear()
          cmd = build_get_notification_attrs_cmd(uid)
          await client.write_gatt_char(ANCS_CONTROL_POINT_UUID, cmd, response=True)
          try:
            await asyncio.wait_for(resp_done.wait(), timeout=2.0)
          except asyncio.TimeoutError:
            pending_buf.clear()
            resp_done.set()

    await client.start_notify(ANCS_DATA_SOURCE_UUID, on_data_source)
    await client.start_notify(ANCS_NOTIFICATION_SOURCE_UUID, on_notification_source)
    while client.is_connected:
      await asyncio.sleep(1.0)


def main() -> None:
  parser = argparse.ArgumentParser(description="BLE ANCS turn-by-turn bridge for Pacifica Companion")
  parser.add_argument("--check", action="store_true", help="Print BLE hardware/software readiness JSON and exit")
  parser.add_argument("--address", help="Paired iPhone BLE address")
  parser.add_argument("--url", default="http://127.0.0.1:8088", help="Companion base URL")
  args = parser.parse_args()

  if args.check:
    print(json.dumps(check_ble_environment(), indent=2))
    return
  if not args.address:
    parser.error("--address is required when not using --check")
  asyncio.run(run_bridge(args.address, args.url))


if __name__ == "__main__":
  main()
