from types import SimpleNamespace as NS

from opendbc.can.packer import CANPacker
from opendbc.car.honda.interface import CarInterface
from opendbc.car.honda.values import CAR
from opendbc.car.structs import car
from openpilot.selfdrive.car.honda_signd import HondaSignDecoder, SIGN_STOP, SignObservation, supports_honda_signs


def fixture(dual=False):
  cp = CarInterface.get_non_essential_params(CAR.HONDA_ACCORD_11G)
  if dual:
    cp.safetyConfigs = [car.CarParams.SafetyConfig.new_message(), car.CarParams.SafetyConfig.new_message()]
  decoder = HondaSignDecoder(cp)
  return decoder, CANPacker(decoder.parser.dbc_name), cp


def frame(packer, bus, code=SIGN_STOP, **values):
  address, dat, src = packer.make_can_msg("CAMERA_MESSAGES", bus, {"ROAD_SIGN": code, **values})
  return NS(address=address, dat=dat, src=src)


def observation(decoder, frames, timestamp):
  raw = decoder.update(frames, timestamp)
  return SignObservation.unpack(raw) if raw is not None else None


def test_candidate_is_not_claimed_as_verified_vehicle_support():
  _, _, cp = fixture()
  assert not supports_honda_signs(cp)
  assert not supports_honda_signs(None)


def test_pinned_dbc_sign_field_is_byte_three():
  decoder, packer, _ = fixture()
  sample = frame(packer, decoder.bus)
  assert sample.dat[3] == SIGN_STOP
  assert sample.dat[2] == 0
  obs = observation(decoder, [sample], 1_000_000_000)
  assert obs.code == SIGN_STOP and obs.event_mono == obs.received_mono


def test_old_byte_two_code_is_speed_limit_not_stop():
  decoder, packer, _ = fixture()
  sample = frame(packer, decoder.bus, code=0, SPEED_LIMIT_TYPE=3, SPEED_LIMIT_INDEX=25)
  assert sample.dat[2] == 121
  obs = observation(decoder, [sample], 1_000_000_000)
  assert obs.code == 0 and obs.event_mono == 0


def test_length_checksum_and_counter_are_checked():
  decoder, packer, _ = fixture()
  sample = frame(packer, decoder.bus)
  assert decoder.update([NS(src=sample.src, address=sample.address, dat=sample.dat[:3])], 1_000_000_000) is None
  bad = bytearray(sample.dat)
  bad[-1] ^= 1
  assert decoder.update([NS(src=sample.src, address=sample.address, dat=bytes(bad))], 1_010_000_000) is None

  decoder, packer, _ = fixture()
  sample = frame(packer, decoder.bus)
  assert decoder.update([sample], 1_000_000_000) is not None
  assert decoder.update([sample], 1_010_000_000) is None
  assert decoder.update([frame(packer, decoder.bus)], 1_020_000_000) is not None


def test_actual_camera_bus_offset_is_used():
  decoder, packer, _ = fixture(dual=True)
  assert decoder.bus == 6
  sample = frame(packer, 2)
  assert decoder.update([sample], 1_000_000_000) is None
  assert decoder.update([NS(src=6, address=sample.address, dat=sample.dat)], 1_010_000_000) is not None


def test_short_event_survives_clear_frame_in_same_batch():
  decoder, packer, _ = fixture()
  obs = observation(decoder, [frame(packer, decoder.bus), frame(packer, decoder.bus, 0)], 1_000_000_000)
  assert obs.code == 0
  assert obs.event_mono == 1_000_000_000


def test_periodic_code_does_not_refresh_event_time():
  decoder, packer, _ = fixture()
  for i in range(600):
    obs = observation(decoder, [frame(packer, decoder.bus)], 1_000_000_000 + i * 10_000_000)
  assert obs.event_mono == 1_000_000_000
  assert obs.received_mono == 6_990_000_000


def test_new_event_requires_stable_clear():
  decoder, packer, _ = fixture()
  observation(decoder, [frame(packer, decoder.bus)], 1_000_000_000)
  observation(decoder, [frame(packer, decoder.bus, 0)], 1_010_000_000)
  obs = observation(decoder, [frame(packer, decoder.bus)], 1_020_000_000)
  assert obs.event_mono == 1_000_000_000
  for i in range(52):
    observation(decoder, [frame(packer, decoder.bus, 0)], 1_030_000_000 + i * 10_000_000)
  obs = observation(decoder, [frame(packer, decoder.bus)], 1_550_000_000)
  assert obs.event_mono == 1_550_000_000


def test_old_packet_timestamp_is_not_republished():
  decoder, packer, _ = fixture()
  assert decoder.update([frame(packer, decoder.bus)], 1_000_000_000) is not None
  assert decoder.update([frame(packer, decoder.bus)], 999_000_000) is None


def test_bad_protocol_payload_is_rejected():
  assert SignObservation.unpack(bytes(3)) is None
  assert SignObservation.unpack(SignObservation(SIGN_STOP, 2, 1).pack()) is None
