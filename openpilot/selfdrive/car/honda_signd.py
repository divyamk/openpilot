"""Publish actual Accord 11G camera sign receptions, without cached object data."""
import struct

SIGN_SERVICE = "customReservedRawData1"
SIGN_VERSION = 3
SIGN_STOP = 121
SIGN_RECORD = struct.Struct("<BBQ")
SIGN_BUS, SIGN_ADDR, SIGN_BYTE = 2, 0x35E, 2


def sign_payload(frames, received_mono: int) -> bytes | None:
  payload = None
  for frame in frames:
    if frame.src == SIGN_BUS and frame.address == SIGN_ADDR and len(frame.dat) > SIGN_BYTE:
      payload = SIGN_RECORD.pack(SIGN_VERSION, frame.dat[SIGN_BYTE], received_mono)
  return payload


def main():
  from openpilot.cereal import messaging

  can_sock = messaging.sub_sock('can', conflate=False, timeout=100)
  pm = messaging.PubMaster([SIGN_SERVICE])
  while True:
    for msg in messaging.drain_sock(can_sock, wait_for_one=True):
      payload = sign_payload(msg.can, msg.logMonoTime)
      if payload is not None:
        out = messaging.new_message(None, valid=True)
        out.customReservedRawData1 = payload
        pm.send(SIGN_SERVICE, out)


if __name__ == "__main__":
  main()
