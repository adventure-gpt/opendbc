import unittest
from unittest import mock

import numpy as np

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.structs import CarParams
from opendbc.car.fw_versions import build_fw_dict
from opendbc.car.hyundai.interface import RADAR_INTERCEPTOR_ADDR, CarInterface
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR
from opendbc.car.hyundai.values import CAR, CarControllerParams, DATE_FW_ECUS, CANFD_FUZZY_WHITELIST, \
                                         PLATFORM_CODE_ECUS, HYUNDAI_VERSION_REQUEST_LONG, \
                                         HyundaiFlags, get_platform_codes, HyundaiSafetyFlags, match_fw_to_car_fuzzy, min_accel, \
                                         radar_moved_to_camera_side
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.testing import fuzzy_test

Ecu = CarParams.Ecu

# Some platforms have date codes in a different format we don't yet parse (or are missing).
# For now, assert list of expected missing date cars
NO_DATES_PLATFORMS = {
  # CAN FD
  CAR.KIA_SPORTAGE_5TH_GEN,
  CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN,
  CAR.HYUNDAI_TUCSON_4TH_GEN,
  # CAN
  CAR.HYUNDAI_ELANTRA,
  CAR.HYUNDAI_ELANTRA_GT_I30,
  CAR.KIA_CEED,
  CAR.KIA_CEED_PHEV,
  CAR.KIA_FORTE,
  CAR.KIA_OPTIMA_G4,
  CAR.KIA_OPTIMA_G4_FL,
  CAR.KIA_SORENTO,
  CAR.HYUNDAI_KONA,
  CAR.HYUNDAI_KONA_EV,
  CAR.HYUNDAI_KONA_EV_2022,
  CAR.HYUNDAI_KONA_HEV,
  CAR.HYUNDAI_SONATA_LF,
  CAR.HYUNDAI_VELOSTER,
  CAR.HYUNDAI_KONA_2022,
}

CANFD_EXPECTED_ECUS = {Ecu.fwdCamera, Ecu.fwdRadar}

# CAN-only feature flags that should not appear on CAN FD platforms
CAN_FEATURE_FLAGS = (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS | HyundaiFlags.CHECKSUM_CRC8 |
                     HyundaiFlags.CHECKSUM_6B | HyundaiFlags.LEGACY | HyundaiFlags.UNSUPPORTED_LONGITUDINAL |
                     HyundaiFlags.CAMERA_SCC)


def cars_with(flags):
  return {c for c in CAR if c.config.flags & flags}


class TestHyundaiFingerprint(unittest.TestCase):
  def test_feature_detection(self):
    # LKA steering
    for lka_steering in (True, False):
      fingerprint = gen_empty_fingerprint()
      if lka_steering:
        cam_can = CanBus(None, fingerprint).CAM
        fingerprint[cam_can] = [0x50, 0x110]  # LKA steering messages
      CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG) == lka_steering

    # radar available
    for radar in (True, False):
      fingerprint = gen_empty_fingerprint()
      if radar:
        fingerprint[1][RADAR_START_ADDR] = 8
      CP = CarInterface.get_params(CAR.HYUNDAI_SONATA, fingerprint, [], False, False, False)
      assert CP.radarUnavailable != radar

  def test_alternate_limits(self):
    # Alternate lateral control limits, for high torque cars, verify Panda safety mode flag is set
    fingerprint = gen_empty_fingerprint()
    for car_model in CAR:
      CP = CarInterface.get_params(car_model, fingerprint, [], False, False, False)
      assert bool(CP.flags & HyundaiFlags.ALT_LIMITS) == bool(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.ALT_LIMITS)

  def test_can_features(self):
    for car_model in CAR:
      flags = car_model.config.flags
      # Test no EV/HEV with cluster/TCU gears (should all use ELECT_GEAR)
      if flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
        assert not (flags & (HyundaiFlags.CLUSTER_GEARS | HyundaiFlags.TCU_GEARS))

      # Test CAN FD car not in CAN feature lists
      if flags & HyundaiFlags.CANFD:
        assert not (flags & CAN_FEATURE_FLAGS), "CAN FD car unexpectedly has a CAN feature flag"

  def test_hybrid_ev_flags(self):
    for car_model in CAR:
      flags = car_model.config.flags
      assert not (flags & HyundaiFlags.HYBRID and flags & HyundaiFlags.EV), "Shared cars between hybrid and EV"
      assert not (flags & HyundaiFlags.CANFD and flags & HyundaiFlags.HYBRID), \
        "Hard coding CAN FD cars as hybrid is no longer supported"

  def test_canfd_ecu_whitelist(self):
    # Asserts only expected Ecus can exist in database for CAN-FD cars
    for car_model in CAR:
      if not (car_model.config.flags & HyundaiFlags.CANFD):
        continue
      ecus = {fw[0] for fw in FW_VERSIONS[car_model].keys()}
      ecus_not_in_whitelist = ecus - CANFD_EXPECTED_ECUS
      ecu_strings = ", ".join([f"Ecu.{ecu}" for ecu in ecus_not_in_whitelist])
      assert len(ecus_not_in_whitelist) == 0, \
                       f"{car_model}: Car model has unexpected ECUs: {ecu_strings}"

  def test_blacklisted_parts(self):
    # Asserts no ECUs known to be shared across platforms exist in the database.
    # Tucson having Santa Cruz camera and EPS for example
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        if car_model == CAR.HYUNDAI_SANTA_CRUZ_1ST_GEN:
          raise unittest.SkipTest("Skip checking Santa Cruz for its parts")

        for code, _ in get_platform_codes(ecus[(Ecu.fwdCamera, 0x7c4, None)]):
          if b"-" not in code:
            continue
          part = code.split(b"-")[1]
          assert not part.startswith(b'CW'), "Car has bad part number"

  def test_correct_ecu_response_database(self):
    """
    Assert standard responses for certain ECUs, since they can
    respond to multiple queries with different data
    """
    expected_fw_prefix = HYUNDAI_VERSION_REQUEST_LONG[1:]
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          assert all(fw.startswith(expected_fw_prefix) for fw in fws), \
                          f"FW from unexpected request in database: {(ecu, fws)}"

  @fuzzy_test(max_examples=100)
  def test_platform_codes_fuzzy_fw(self, fuzzy):
    """Ensure function doesn't raise an exception"""
    get_platform_codes(fuzzy.list(fuzzy.binary))

  def test_expected_platform_codes(self):
    # Ensures we don't accidentally add multiple platform codes for a car unless it is intentional
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          # Third and fourth character are usually EV/hybrid identifiers
          codes = {code.split(b"-")[0][:2] for code, _ in get_platform_codes(fws)}
          if car_model == CAR.HYUNDAI_PALISADE:
            assert codes == {b"LX", b"ON"}, f"Car has unexpected platform codes: {car_model} {codes}"
          elif car_model == CAR.HYUNDAI_KONA_EV and ecu[0] == Ecu.fwdCamera:
            assert codes == {b"OE", b"OS"}, f"Car has unexpected platform codes: {car_model} {codes}"
          else:
            assert len(codes) == 1, f"Car has multiple platform codes: {car_model} {codes}"

  # Tests for platform codes, part numbers, and FW dates which Hyundai will use to fuzzy
  # fingerprint in the absence of full FW matches:
  def test_platform_code_ecus_available(self):
    # TODO: add queries for these non-CAN FD cars to get EPS
    no_eps_platforms = cars_with(HyundaiFlags.CANFD) | {CAR.KIA_SORENTO, CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL, CAR.KIA_OPTIMA_H, CAR.KIA_K7_2017,
                                    CAR.KIA_OPTIMA_H_G4_FL, CAR.HYUNDAI_SONATA_LF, CAR.HYUNDAI_TUCSON, CAR.GENESIS_G90, CAR.GENESIS_G80, CAR.HYUNDAI_ELANTRA}

    # Asserts ECU keys essential for fuzzy fingerprinting are available on all platforms
    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for platform_code_ecu in PLATFORM_CODE_ECUS:
          if platform_code_ecu in (Ecu.fwdRadar, Ecu.eps) and car_model == CAR.HYUNDAI_GENESIS:
            continue
          if platform_code_ecu == Ecu.eps and car_model in no_eps_platforms:
            continue
          assert platform_code_ecu in [e[0] for e in ecus]

  def test_fw_format(self):
    # Asserts:
    # - every supported ECU FW version returns one platform code
    # - every supported ECU FW version has a part number
    # - expected parsing of ECU FW dates

    for car_model, ecus in FW_VERSIONS.items():
      with self.subTest(car_model=car_model.value):
        for ecu, fws in ecus.items():
          if ecu[0] not in PLATFORM_CODE_ECUS:
            continue

          codes = set()
          for fw in fws:
            result = get_platform_codes([fw])
            assert 1 == len(result), f"Unable to parse FW: {fw}"
            codes |= result

          if ecu[0] not in DATE_FW_ECUS or car_model in NO_DATES_PLATFORMS:
            assert all(date is None for _, date in codes)
          else:
            assert all(date is not None for _, date in codes)

          if car_model == CAR.HYUNDAI_GENESIS:
            raise unittest.SkipTest("No part numbers for car model")

          # Hyundai places the ECU part number in their FW versions, assert all parsable
          # Some examples of valid formats: b"56310-L0010", b"56310L0010", b"56310/M6300"
          assert all(b"-" in code for code, _ in codes), \
                          f"FW does not have part number: {fw}"

  def test_platform_codes_spot_check(self):
    # Asserts basic platform code parsing behavior for a few cases
    results = get_platform_codes([b"\xf1\x00DH LKAS 1.1 -150210"])
    assert results == {(b"DH", b"150210")}

    # Some cameras and all radars do not have dates
    results = get_platform_codes([b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         "])
    assert results == {(b"AEhe-G2000", None)}

    results = get_platform_codes([b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         "])
    assert results == {(b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00DH LKAS 1.1 -150210",
      b"\xf1\x00AEhe SCC H-CUP      1.01 1.01 96400-G2000         ",
      b"\xf1\x00CV1_ RDR -----      1.00 1.01 99110-CV000         ",
    ])
    assert results == {(b"DH", b"150210"), (b"AEhe-G2000", None), (b"CV1-CV000", None)}

    results = get_platform_codes([
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.07 99211-S8100 220222",
      b"\xf1\x00LX2 MFC  AT USA LHD 1.00 1.08 99211-S8100 211103",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.01 99211-S9100 190405",
      b"\xf1\x00ON  MFC  AT USA LHD 1.00 1.03 99211-S9100 190720",
    ])
    assert results == {(b"LX2-S8100", b"220222"), (b"LX2-S8100", b"211103"),
                               (b"ON-S9100", b"190405"), (b"ON-S9100", b"190720")}

  def test_fuzzy_excluded_platforms(self):
    # Asserts a list of platforms that will not fuzzy fingerprint with platform codes due to them being shared.
    # This list can be shrunk as we combine platforms and detect features
    excluded_platforms = {
      CAR.GENESIS_G70,            # shared platform code, part number, and date
      CAR.GENESIS_G70_2020,
    }
    excluded_platforms |= cars_with(HyundaiFlags.CANFD) - cars_with(HyundaiFlags.EV) - CANFD_FUZZY_WHITELIST  # shared platform codes
    excluded_platforms |= NO_DATES_PLATFORMS  # date codes are required to match

    platforms_with_shared_codes = set()
    for platform, fw_by_addr in FW_VERSIONS.items():
      car_fw = []
      for ecu, fw_versions in fw_by_addr.items():
        ecu_name, addr, sub_addr = ecu
        for fw in fw_versions:
          car_fw.append(CarParams.CarFw(ecu=ecu_name, fwVersion=fw, address=addr,
                                        subAddress=0 if sub_addr is None else sub_addr))

      CP = CarParams(carFw=car_fw)
      matches = match_fw_to_car_fuzzy(build_fw_dict(CP.carFw), CP.carVin, FW_VERSIONS)
      if len(matches) == 1:
        assert list(matches)[0] == platform
      else:
        platforms_with_shared_codes.add(platform)

    assert platforms_with_shared_codes == excluded_platforms


class TestWhiskersPilot(unittest.TestCase):
  """The stronger braking limit and the radar interceptor, from CarParams through the controller to what panda lets out"""

  # FCA11 from a public log of a Sonata whose radar warned of a crash and got the brakes ready, without braking
  FCA11_IDLE, FCA11_WARNING = bytes.fromhex("00004900a07ffe29"), bytes.fromhex("0f004900008a1c8e")

  @staticmethod
  def params(candidate=CAR.HYUNDAI_SONATA, long=True, interceptor=False, strong=False):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x38D] = 8  # FCA11
    if interceptor:
      fingerprint[0][RADAR_INTERCEPTOR_ADDR] = 8
    CP = CarInterface.get_params(candidate, fingerprint, [], alpha_long=long, is_release=False, docs=False)
    if strong:
      CP.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.STRONG_BRAKING.value
    return CP

  def drive(self, CP, accel, frames=200, can=()):
    """Every message the car controller sends for an acceleration, checked by panda's safety code"""
    CI = CarInterface(CP)
    safety = libsafety_py.libsafety
    self.assertEqual(0, safety.set_safety_hooks(CP.safetyConfigs[-1].safetyModel.raw if hasattr(CP.safetyConfigs[-1].safetyModel, "raw") else
                                                CarParams.SafetyModel.hyundai, CP.safetyConfigs[-1].safetyParam))
    safety.init_tests()
    safety.set_controls_allowed(True)
    CC = structs.CarControl()
    CC.enabled = CC.longActive = True
    CC.actuators.accel = accel
    CC.actuators.longControlState = structs.CarControl.Actuators.LongControlState.pid
    sent = []
    for i in range(frames):
      CS = CI.update([(i * 10_000_000, [CanData(*m) for m in can])])
      _, msgs = CI.apply(CC.as_reader(), i * 10_000_000)
      for addr, dat, bus in msgs:
        self.assertTrue(safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), (hex(addr), accel))
        sent.append((addr, dat))
    return CS, sent

  @staticmethod
  def requested(sent):
    # SCC12 aReqRaw and aReqValue, 11 bits each, 0.01 m/s^2 from -10.23
    raw = [int.from_bytes(dat, "little") for addr, dat in sent if addr == 0x421]
    return [((r >> 24) & 0x7FF) * 0.01 - 10.23 for r in raw], [((r >> 37) & 0x7FF) * 0.01 - 10.23 for r in raw]

  def test_braking_limit_is_opt_in(self):
    self.assertEqual(CarControllerParams.ACCEL_MIN, -3.5)
    for candidate in CAR:
      for long in (False, True):
        CP = self.params(candidate, long)
        self.assertFalse(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.STRONG_BRAKING)
        self.assertEqual(min_accel(CP), -3.5)
        self.assertEqual(CarInterface.get_pid_accel_limits(CP, 10., 20.), (-3.5, 2.0))

        # the limit only moves where panda's does
        strong = self.params(candidate, long, strong=True)
        moves = strong.openpilotLongitudinalControl and not strong.flags & HyundaiFlags.CANFD
        self.assertEqual(min_accel(strong), -6.0 if moves else -3.5)

  def test_controller_uses_the_whole_limit_and_panda_accepts_it(self):
    for strong, limit in ((False, -3.5), (True, -6.0)):
      for accel in (-10., -6., -5., -3.51, -3.5, -1., 0., 2., 5.):
        _, sent = self.drive(self.params(strong=strong), accel)
        for signal in self.requested(sent):
          self.assertTrue(signal)
          np.testing.assert_allclose(signal, float(np.clip(accel, limit, 2.0)), atol=0.0051)

  def test_brake_jerk_unchanged_in_ordinary_driving(self):
    usual, strong = ([(addr, dat) for addr, dat in self.drive(self.params(strong=s), -3.5)[1]] for s in (False, True))
    self.assertEqual(usual, strong)

  def test_radar_interceptor_detection(self):
    CP = self.params(interceptor=True)
    self.assertTrue(CP.flags & HyundaiFlags.KEEP_RADAR)
    self.assertTrue(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.RADAR_INTERCEPTOR)
    self.assertFalse(self.params().flags & HyundaiFlags.KEEP_RADAR)

    # without openpilot longitudinal the interceptor lets everything through, and so does everything here
    self.assertFalse(self.params(long=False, interceptor=True).safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.RADAR_INTERCEPTOR)

    for candidate in CAR:
      CP = self.params(candidate, interceptor=True)
      if CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD):
        self.assertFalse(CP.flags & HyundaiFlags.KEEP_RADAR, candidate)

  def test_radar_stays_on_with_interceptor(self):
    for interceptor in (False, True):
      with mock.patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
        CP = self.params(interceptor=interceptor)
        CarInterface.init(CP, None, None)
        self.assertEqual(disable_ecu.called, not interceptor)

      addrs = {addr for addr, _ in self.drive(CP, -1.0)[1]}
      self.assertLessEqual({0x340, 0x420, 0x421, 0x50A, 0x389}, addrs)
      radar_msgs = {0x38D, 0x483, 0x4A2, 0x7D0}  # FCA11, FCA12, FRT_RADAR11, radar diagnostics
      self.assertEqual(addrs & radar_msgs, set() if interceptor else radar_msgs)

  def test_radar_moved_to_camera_side(self):
    CP = self.params()
    self.assertTrue(radar_moved_to_camera_side(CP))
    self.assertEqual(CP.safetyConfigs[-1].safetyParam, HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CAMERA_SCC)
    with mock.patch("opendbc.car.hyundai.interface.disable_ecu") as disable_ecu:
      CarInterface.init(CP, None, None)
      self.assertFalse(disable_ecu.called)
    CS, sent = self.drive(CP, -1.0, can=[(0x38D, self.FCA11_WARNING, 2)])
    self.assertTrue(CS.stockFcw)
    self.assertFalse({addr for addr, _ in sent} & {0x38D, 0x483, 0x4A2, 0x7D0})

    # panda passes the radar's AEB to the car and holds back its SCC
    safety = libsafety_py.libsafety
    for addr, forwarded in ((0x38D, True), (0x483, True), (0x4A2, True), (0x7D8, True), (0x420, False), (0x421, False), (0x50A, False), (0x389, False)):
      self.assertEqual(safety.safety_fwd_hook(2, addr), 0 if forwarded else -1, hex(addr))
    # and stops openpilot if the radar turns out to be on the car's side
    safety.safety_rx_hook(libsafety_py.make_CANPacket(0x421, 0, bytes(8)))
    self.assertTrue(safety.get_relay_malfunction())

    for candidate in CAR:
      CP = self.params(candidate)
      if CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD):
        before = CP.flags, CP.safetyConfigs[-1].safetyParam
        self.assertFalse(radar_moved_to_camera_side(CP))
        self.assertEqual(before, (CP.flags, CP.safetyConfigs[-1].safetyParam))

  def test_reads_factory_fca_with_interceptor(self):
    # (FCA11, FCW, AEB). There is no public log of a Sonata's AEB braking, so that one is the warning with the brake command set
    braking = bytearray(self.FCA11_WARNING)
    braking[2] |= 0x10  # FCA_CmdAct
    for dat, fcw, aeb in ((self.FCA11_IDLE, False, False), (self.FCA11_WARNING, True, False), (bytes(braking), False, True)):
      for interceptor in (False, True):
        CS, sent = self.drive(self.params(interceptor=interceptor), 1.0, can=[(0x38D, dat, 0)] if interceptor else [])
        self.assertEqual((CS.stockFcw, CS.stockAeb), (fcw, aeb) if interceptor else (False, False))
        if interceptor and aeb:
          self.assertLessEqual(max(self.requested(sent)[0][2:]), 0.0)  # no pulling against it
