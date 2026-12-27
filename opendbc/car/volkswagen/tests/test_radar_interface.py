import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.volkswagen.radar_interface import RadarInterface
from opendbc.car.volkswagen.values import CAR, DBC, VolkswagenFlags


class TestVolkswagenRadarInterface(unittest.TestCase):
  def test_gateway_strukturen_keeps_bus_and_distance_margin(self):
    variants = (
      (CAR.CUPRA_BORN_MK1, VolkswagenFlags.MEB),
      (CAR.VOLKSWAGEN_ID4_MK2, VolkswagenFlags.MEB | VolkswagenFlags.MEB_GEN2),
      (CAR.VOLKSWAGEN_GOLF_MK8, VolkswagenFlags.MQB_EVO),
    )
    for car, flags in variants:
      with self.subTest(car=car):
        cp = structs.CarParams.new_message(carFingerprint=str(car), flags=int(flags),
                                          networkLocation=structs.CarParams.NetworkLocation.gateway)
        cp.init("safetyConfigs", 1)
        radar = RadarInterface(cp, structs.CarParamsSP())
        packer = CANPacker(DBC[car][Bus.radar])
        values = {"Same_Lane_01_ObjectID": 1, "Same_Lane_01_Long_Distance": 25.0}

        other_side = packer.make_can_msg("Strukturen_01", 0, values)
        self.assertIsNone(radar.update([(10_000_000, [other_side])]))

        valid = packer.make_can_msg("Strukturen_01", 2, values)
        data = radar.update([(50_000_000, [valid])])
        self.assertFalse(data.errors.radarUnavailableTemporary)
        self.assertEqual([p.dRel for p in data.points], [23.5])

        invalid = packer.make_can_msg("Strukturen_01", 2, {**values, "Distance_Status": 3})
        data = radar.update([(90_000_000, [invalid])])
        self.assertTrue(data.errors.radarUnavailableTemporary)
        self.assertEqual(len(data.points), 0)

        data = radar.update([(130_000_000, [valid])])
        self.assertFalse(data.errors.radarUnavailableTemporary)
        self.assertEqual([p.dRel for p in data.points], [23.5])

  def test_gateway_radar_uses_panda_bus_offset(self):
    car = CAR.CUPRA_BORN_MK1
    cp = structs.CarParams.new_message(carFingerprint=str(car), flags=int(VolkswagenFlags.MEB),
                                      networkLocation=structs.CarParams.NetworkLocation.gateway)
    cp.init("safetyConfigs", 2)
    radar = RadarInterface(cp, structs.CarParamsSP())
    packer = CANPacker(DBC[car][Bus.radar])
    values = {"Same_Lane_01_ObjectID": 1, "Same_Lane_01_Long_Distance": 25.0}

    self.assertIsNone(radar.update([(10_000_000, [packer.make_can_msg("Strukturen_01", 2, values)])]))
    data = radar.update([(50_000_000, [packer.make_can_msg("Strukturen_01", 6, values)])])
    self.assertEqual([p.dRel for p in data.points], [23.5])
