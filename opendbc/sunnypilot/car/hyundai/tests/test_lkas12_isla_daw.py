import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai import hyundaican
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP
from opendbc.sunnypilot.car.interfaces import setup_interfaces


class TestHyundaiLkas12IslaDaw(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker("hyundai_can_generated")
    self.cam_parser = CANParser("hyundai_can_generated", [("LKAS11", 100), ("LKAS12", float("nan")), ("CAM_0x42d", float("nan"))], 2)
    self.pt_parser = CANParser("hyundai_can_generated", [("LKAS11", 100), ("LKAS12", float("nan")), ("CAM_0x42d", float("nan"))], 0)

  def _parse_cam(self, lkas11_hex: str, lkas12_hex: str, cam_42d_hex: str | None = None):
    frames = [
      (0x340, bytes.fromhex(lkas11_hex), 2),
      (0x53E, bytes.fromhex(lkas12_hex), 2),
    ]
    if cam_42d_hex is not None:
      frames.append((0x42D, bytes.fromhex(cam_42d_hex), 2))
    self.cam_parser.update([(1_000_000, frames)])
    if cam_42d_hex is not None:
      return dict(self.cam_parser.vl["LKAS11"]), dict(self.cam_parser.vl["LKAS12"]), dict(self.cam_parser.vl["CAM_0x42d"])
    return dict(self.cam_parser.vl["LKAS11"]), dict(self.cam_parser.vl["LKAS12"])

  @staticmethod
  def _get_cp_sp(candidate, fp, params_list=None):
    CP = CarInterface.get_params(candidate, fp, [], False, False, False)
    CP_SP = CarInterface.get_params_sp(CP, candidate, fp, [], False, False, False)
    setup_interfaces(CarInterface, CP, CP_SP, params_list=params_list)
    return CP, CP_SP

  def test_opt_in_interface_flags_and_safety_params(self):
    fp = gen_empty_fingerprint()
    fp[2][0x53E] = 8
    fp[2][0x42D] = 8

    # Default off: capability flags are detected, but active intercept and safetyParam bits stay off
    _, CP_SP_default = self._get_cp_sp(CAR.HYUNDAI_KONA_EV_2022, fp, params_list=[])
    self.assertTrue(CP_SP_default.flags & HyundaiFlagsSP.HAS_LKAS12)
    self.assertTrue(CP_SP_default.flags & HyundaiFlagsSP.CAMERA_SCC_LKAS12)
    self.assertTrue(CP_SP_default.flags & HyundaiFlagsSP.HAS_CAM_0X42D)
    self.assertFalse(CP_SP_default.flags & HyundaiFlagsSP.MUTE_ISLA_LKAS12)
    self.assertFalse(CP_SP_default.flags & HyundaiFlagsSP.SUPPRESS_DAW_LKAS12)
    self.assertFalse(CP_SP_default.flags & HyundaiFlagsSP.MUTE_ISLA_42D)
    self.assertFalse(CP_SP_default.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_LKAS12)
    self.assertFalse(CP_SP_default.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_42D)
    self.assertFalse(CP_SP_default.safetyParam & HyundaiSafetyFlagsSP.CCNC)

    # ISLA chime mute enabled only (with Python bools from Params.get(return_default=True))
    _, CP_SP_isla = self._get_cp_sp(
      CAR.HYUNDAI_KONA_EV_2022, fp,
      params_list=[{"HyundaiMuteIslaChimes": True, "HyundaiSuppressDawWarnings": False}],
    )
    self.assertTrue(CP_SP_isla.flags & HyundaiFlagsSP.MUTE_ISLA_LKAS12)
    self.assertTrue(CP_SP_isla.flags & HyundaiFlagsSP.MUTE_ISLA_42D)
    self.assertFalse(CP_SP_isla.flags & HyundaiFlagsSP.SUPPRESS_DAW_LKAS12)
    self.assertTrue(CP_SP_isla.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_LKAS12)
    self.assertTrue(CP_SP_isla.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_42D)

    # DAW suppression enabled only (also accepts string "1"/"0"): whitelists LKAS12 (0x53E) TX without 0x42D TX
    _, CP_SP_daw = self._get_cp_sp(
      CAR.HYUNDAI_KONA_EV_2022, fp,
      params_list=[{"HyundaiMuteIslaChimes": "0", "HyundaiSuppressDawWarnings": "1"}],
    )
    self.assertFalse(CP_SP_daw.flags & HyundaiFlagsSP.MUTE_ISLA_LKAS12)
    self.assertTrue(CP_SP_daw.flags & HyundaiFlagsSP.SUPPRESS_DAW_LKAS12)
    self.assertFalse(CP_SP_daw.flags & HyundaiFlagsSP.MUTE_ISLA_42D)
    self.assertTrue(CP_SP_daw.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_LKAS12)
    self.assertFalse(CP_SP_daw.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_42D)

    # 6-byte legacy LKAS12 ignores both toggles
    fp6 = gen_empty_fingerprint()
    fp6[2][0x53E] = 6
    _, CP_SP6 = self._get_cp_sp(
      CAR.HYUNDAI_KONA_EV_2022, fp6,
      params_list=[{"HyundaiMuteIslaChimes": True, "HyundaiSuppressDawWarnings": True}],
    )
    self.assertTrue(CP_SP6.flags & HyundaiFlagsSP.HAS_LKAS12)
    self.assertFalse(CP_SP6.flags & HyundaiFlagsSP.CAMERA_SCC_LKAS12)
    self.assertFalse(CP_SP6.flags & HyundaiFlagsSP.MUTE_ISLA_LKAS12)
    self.assertFalse(CP_SP6.flags & HyundaiFlagsSP.SUPPRESS_DAW_LKAS12)
    self.assertFalse(CP_SP6.safetyParam & HyundaiSafetyFlagsSP.MUTE_ISLA_LKAS12)

  def test_create_lkas12_passthrough_and_suppression(self):
    _, lkas12_warn = self._parse_cam("fc83002466005704", "0300646408166410")
    self.assertEqual(lkas12_warn["CF_LkasDawStatus"], 6)
    self.assertEqual(lkas12_warn["CF_Lkas_DawWarn"], 1)

    addr, dat, bus = hyundaican.create_lkas12(self.packer, lkas12_warn, mute_isla=False, suppress_daw=False)
    self.assertEqual((addr, bus), (0x53E, 0))
    self.assertEqual(dat.hex(), "0300646408166410")

    _, dat_suppressed, _ = hyundaican.create_lkas12(self.packer, lkas12_warn, mute_isla=True, suppress_daw=True)
    self.pt_parser.update([(2_000_000, [(0x53E, dat_suppressed, 0)])])
    out = self.pt_parser.vl["LKAS12"]
    self.assertEqual(dat_suppressed[5], 0x05)
    self.assertEqual(out["CF_Lkas_DawSysState"], 3)
    self.assertEqual(out["CF_LkasDawStatus"], 5)
    self.assertEqual(out["CF_Lkas_DawWarn"], 0)
    self.assertEqual(out["CF_Lkas_TsrSpeed_Display_Clu"], 100)
    self.assertEqual(out["CF_LkasTsrSpeed_Display_Navi"], 100)
    self.assertEqual(out["CF_Lkas_TsrSlifOpt"], 2)
    self.assertEqual(out["ISLA_SpdWrn"], 1)

    _, lkas12_drop = self._parse_cam("fc0300246600f704", "0300646408026430")
    _, dat_drop, _ = hyundaican.create_lkas12(self.packer, lkas12_drop, mute_isla=True, suppress_daw=True)
    self.pt_parser.update([(3_000_000, [(0x53E, dat_drop, 0)])])
    out_drop = self.pt_parser.vl["LKAS12"]
    self.assertEqual(dat_drop[5], 0x05)
    self.assertEqual(out_drop["CF_LkasDawStatus"], 5)
    self.assertEqual(out_drop["ISLA_SpdWrn"], 1)

  def test_create_lkas11_clears_daw_fcw_bas_req_but_preserves_fcw(self):
    fp = gen_empty_fingerprint()
    fp[2][0x53E] = 8
    CP = CarInterface.get_params(CAR.HYUNDAI_KONA_EV_2022, fp, [], False, False, False)

    lkas11_warn, _ = self._parse_cam("fc83002466005704", "0300646408166410")
    self.assertEqual(lkas11_warn["CF_Lkas_FcwBasReq"], 1)
    self.assertEqual(lkas11_warn["CF_Lkas_FcwCollisionWarning"], 0)

    _, dat_suppressed, _ = hyundaican.create_lkas11(
      self.packer, 6, CP, 0, False, False, lkas11_warn, False, 3, True, True, True, 0, 0, 2, suppress_daw=True
    )
    self.pt_parser.update([(4_000_000, [(0x340, dat_suppressed, 0)])])
    self.assertEqual(self.pt_parser.vl["LKAS11"]["CF_Lkas_FcwBasReq"], 0)
    self.assertEqual(self.pt_parser.message_states[0x340].counter_fail, 0)

    lkas11_fcw = dict(lkas11_warn, CF_Lkas_FcwCollisionWarning=2)
    _, dat_fcw, _ = hyundaican.create_lkas11(
      self.packer, 7, CP, 0, False, False, lkas11_fcw, False, 3, True, True, True, 0, 0, 2, suppress_daw=True
    )
    self.pt_parser.update([(5_000_000, [(0x340, dat_fcw, 0)])])
    self.assertEqual(self.pt_parser.vl["LKAS11"]["CF_Lkas_FcwBasReq"], 1)

  def test_carcontroller_latches_in_progress_daw_warning_across_disengage(self):
    fp = gen_empty_fingerprint()
    fp[2][0x53E] = 8
    CP, CP_SP = self._get_cp_sp(
      CAR.HYUNDAI_KONA_EV_2022, fp,
      params_list=[{"HyundaiMuteIslaChimes": True, "HyundaiSuppressDawWarnings": True}],
    )
    dbc_names = {Bus.pt: "hyundai_can_generated"}

    CS = CarState(CP, CP_SP)
    CC_ctrl = CarController(dbc_names, CP, CP_SP)
    CS.lkas11, CS.lkas12 = self._parse_cam("fc83002466005704", "0300646408166410")
    CS.clu11 = {s: 0 for s in self.packer.dbc.name_to_msg["CLU11"].sigs}
    CS.out = structs.CarState()

    CC = structs.CarControl(enabled=False, latActive=False)
    CC_SP = structs.CarControlSP()
    CC_SP.mads.enabled = True

    CC_ctrl.frame = 0
    _, sends = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 0)
    by_addr = {addr: dat for addr, dat, _ in sends}
    self.assertEqual(by_addr[0x53E][5], 0x05)
    self.assertEqual(by_addr[0x340][1] & 0x80, 0)
    self.assertTrue(CC_ctrl.daw_warn_latched)

    CC_SP.mads.enabled = False
    CC_ctrl.frame = 10
    _, sends_disengaged = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 100_000_000)
    by_addr_dis = {addr: dat for addr, dat, _ in sends_disengaged}
    self.assertEqual(by_addr_dis[0x53E][5], 0x05)
    self.assertEqual(by_addr_dis[0x340][1] & 0x80, 0)

    CS.lkas11, CS.lkas12 = self._parse_cam("fc0300246600f704", "0300646408016410")
    CC_ctrl.frame = 20
    _, sends_cleared = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 200_000_000)
    by_addr_clr = {addr: dat for addr, dat, _ in sends_cleared}
    self.assertFalse(CC_ctrl.daw_warn_latched)
    self.assertEqual(by_addr_clr[0x53E][5], 0x01)

  def test_create_cam_0x42d_passthrough_and_mute(self):
    _, _, cam_spd_chg = self._parse_cam("fc0300246600f704", "0300323208053200", "800000004df0073e")
    self.assertEqual(cam_spd_chg["ISLA_SpdChg_Chime"], 1)
    self.assertEqual(cam_spd_chg["ISLA_Overspeed_Chime"], 0)

    addr, dat_pass, bus = hyundaican.create_cam_0x42d(self.packer, cam_spd_chg, mute_isla=False)
    self.assertEqual((addr, bus), (0x42D, 0))
    self.assertEqual(dat_pass.hex(), "800000004df0073e")

    _, dat_muted, _ = hyundaican.create_cam_0x42d(self.packer, cam_spd_chg, mute_isla=True)
    self.assertEqual(dat_muted.hex(), "000000004df0073e")

    _, _, cam_overspd = self._parse_cam("fc0300246600f704", "0300282808052830", "40000000b7df27af")
    self.assertEqual(cam_overspd["ISLA_Overspeed_Chime"], 1)
    self.assertEqual(cam_overspd["ISLA_SpdChg_Chime"], 0)
    _, dat_overspd_pass, _ = hyundaican.create_cam_0x42d(self.packer, cam_overspd, mute_isla=False)
    self.assertEqual(dat_overspd_pass.hex(), "40000000b7df27af")
    _, dat_overspd_muted, _ = hyundaican.create_cam_0x42d(self.packer, cam_overspd, mute_isla=True)
    self.assertEqual(dat_overspd_muted.hex(), "00000000b7df27af")

    _, _, cam_low_bits = self._parse_cam("fc0300246600f704", "0300282808052830", "ff11223344556677")
    _, dat_low_muted, _ = hyundaican.create_cam_0x42d(self.packer, cam_low_bits, mute_isla=True)
    self.assertEqual(dat_low_muted.hex(), "3f11223344556677")

  def test_carcontroller_mutes_and_latches_0x42d_chimes(self):
    fp = gen_empty_fingerprint()
    fp[2][0x53E] = 8
    fp[2][0x42D] = 8
    CP, CP_SP = self._get_cp_sp(
      CAR.HYUNDAI_KONA_EV_2022, fp,
      params_list=[{"HyundaiMuteIslaChimes": True}],
    )
    dbc_names = {Bus.pt: "hyundai_can_generated"}

    CS = CarState(CP, CP_SP)
    CC_ctrl = CarController(dbc_names, CP, CP_SP)
    CS.lkas11, CS.lkas12, CS.cam_0x42d = self._parse_cam("fc0300246600f704", "0300282808052830", "40000000b7df27af")
    CS.clu11 = {s: 0 for s in self.packer.dbc.name_to_msg["CLU11"].sigs}
    CS.out = structs.CarState()

    CC = structs.CarControl(enabled=False, latActive=False)
    CC_SP = structs.CarControlSP()
    CC_SP.mads.enabled = True

    CC_ctrl.frame = 0
    _, sends = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 0)
    by_addr = {addr: dat for addr, dat, _ in sends}
    self.assertEqual(by_addr[0x42D].hex(), "00000000b7df27af")
    self.assertTrue(CC_ctrl.isla_chime_latched)

    CC_SP.mads.enabled = False
    CC_ctrl.frame = 10
    _, sends_dis = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 100_000_000)
    by_addr_dis = {addr: dat for addr, dat, _ in sends_dis}
    self.assertEqual(by_addr_dis[0x42D].hex(), "00000000b7df27af")

    CS.lkas11, CS.lkas12, CS.cam_0x42d = self._parse_cam("fc0300246600f704", "0300282808052830", "00000000c7bd079f")
    CC_ctrl.frame = 20
    CC_ctrl.update(CC.as_reader(), CC_SP, CS, 200_000_000)
    self.assertFalse(CC_ctrl.isla_chime_latched)

    CS.lkas11, CS.lkas12, CS.cam_0x42d = self._parse_cam("fc0300246600f704", "0300323208053200", "8000000000d007fa")
    CC_ctrl.frame = 30
    _, sends_manual = CC_ctrl.update(CC.as_reader(), CC_SP, CS, 300_000_000)
    by_addr_man = {addr: dat for addr, dat, _ in sends_manual}
    self.assertEqual(by_addr_man[0x42D].hex(), "8000000000d007fa")


if __name__ == "__main__":
  unittest.main()
