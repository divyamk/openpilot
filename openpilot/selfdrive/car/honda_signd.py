"""Candidate Honda sign decoder. Vehicle support requires validated CAN captures."""
import struct
from dataclasses import dataclass

SIGN_SERVICE = "customReservedRawData1"
SIGN_VERSION = 4
SIGN_STOP = 89
SIGN_RECORD = struct.Struct("<BBQQ")
SIGN_ADDR = 0x35E
SIGN_CLEAR_TIME_NS = 500_000_000
VERIFIED_SIGN_CARS: frozenset[str] = frozenset()


def supports_honda_signs(CP) -> bool:
  return CP is not None and CP.carFingerprint in VERIFIED_SIGN_CARS


@dataclass(frozen=True)
class SignObservation:
  code: int
  event_mono: int
  received_mono: int

  def pack(self) -> bytes:
    return SIGN_RECORD.pack(SIGN_VERSION, self.code, self.event_mono, self.received_mono)

  @classmethod
  def unpack(cls, raw: bytes):
    if len(raw) != SIGN_RECORD.size:
      return None
    version, code, event_mono, received_mono = SIGN_RECORD.unpack(raw)
    if version != SIGN_VERSION or event_mono > received_mono:
      return None
    return cls(code, event_mono, received_mono)


class HondaSignDecoder:
  """Decode the pinned DBC for offline validation; this does not verify a vehicle."""
  def __init__(self, CP):
    from opendbc.can.parser import CANParser
    from opendbc.car import Bus
    from opendbc.car.honda.hondacan import CanBus
    from opendbc.car.honda.values import DBC

    self.bus = CanBus(CP).camera
    self.parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("CAMERA_MESSAGES", 0)], self.bus)
    self.event_mono = 0
    self.received_mono = 0
    self.clear_since = None
    self.armed = True
    self.counter = None

  def update(self, frames, received_mono: int) -> bytes | None:
    if received_mono <= self.received_mono:
      return None
    observation = None
    for frame in frames:
      if frame.src != self.bus or frame.address != SIGN_ADDR or len(frame.dat) != 8:
        continue
      if SIGN_ADDR not in self.parser.update([(received_mono, [(frame.address, bytes(frame.dat), frame.src)])]):
        continue
      signals = self.parser.vl["CAMERA_MESSAGES"]
      counter = int(signals["COUNTER"])
      counter_ok = self.counter is None or counter == (self.counter + 1) % 4
      self.counter = counter
      if not counter_ok:
        continue
      code = int(signals["ROAD_SIGN"])
      if code == SIGN_STOP:
        if self.armed:
          self.event_mono = received_mono
          self.armed = False
        self.clear_since = None
      else:
        if self.clear_since is None:
          self.clear_since = received_mono
        elif received_mono - self.clear_since >= SIGN_CLEAR_TIME_NS:
          self.armed = True
      self.received_mono = received_mono
      # Retain the event across clear packets so a short sign survives conflation.
      observation = SignObservation(code, self.event_mono, received_mono)
    return observation.pack() if observation is not None else None


def main():
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  from openpilot.common.params import Params

  CP = messaging.log_from_bytes(Params().get("CarParams", block=True), car.CarParams)
  if not supports_honda_signs(CP):
    return
  decoder = HondaSignDecoder(CP)
  can_sock = messaging.sub_sock("can", conflate=False, timeout=100)
  pm = messaging.PubMaster([SIGN_SERVICE])
  while True:
    for msg in messaging.drain_sock(can_sock, wait_for_one=True):
      payload = decoder.update(msg.can, msg.logMonoTime)
      if payload is not None:
        out = messaging.new_message(None, valid=True)
        out.customReservedRawData1 = payload
        pm.send(SIGN_SERVICE, out)


if __name__ == "__main__":
  main()
