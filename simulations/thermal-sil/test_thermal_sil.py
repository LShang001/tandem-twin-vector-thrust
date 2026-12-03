"""覆盖独立温控台架的装配、回放和故障行为。"""

from pathlib import Path
import unittest

from thermal_sil import Heater, TemperatureProgram, ThermalMass, Thermometer, ThermostatSoftware, run


class ThermalSilTest(unittest.TestCase):
    def simulate(self, program, sensor, *, actuator=None, plant=None):
        return list(run(program, ThermostatSoftware(), sensor, actuator or Heater(),
                        plant or ThermalMass(), steps=600, dt_s=0.2))

    def test_heats_and_cools_on_program_change(self):
        result = self.simulate(TemperatureProgram(((0, 45), (400, 22))), Thermometer(1))
        self.assertGreater(result[399].next_temperature_c, 42)
        self.assertEqual(result[400].target_c, 22)
        self.assertEqual(result[400].heater_demand, 0)
        self.assertLess(result[-1].next_temperature_c, result[400].temperature_c)

    def test_replay_is_identical_with_same_seed(self):
        program = TemperatureProgram(((0, 45),))
        self.assertEqual(self.simulate(program, Thermometer(11, 0.1)),
                         self.simulate(program, Thermometer(11, 0.1)))
        self.assertNotEqual(self.simulate(program, Thermometer(11, 0.1)),
                            self.simulate(program, Thermometer(12, 0.1)))

    def test_outage_zeroes_request_and_power_decays(self):
        result = self.simulate(TemperatureProgram(((0, 45),)), Thermometer(1, outage=(100, 125)))
        self.assertEqual([r.tick for r in result if r.measured_c is None], list(range(100, 125)))
        self.assertTrue(all(r.heater_demand == 0 for r in result[100:125]))
        self.assertGreater(result[100].heater_w, 0)
        self.assertLess(result[124].heater_w, result[100].heater_w)
        self.assertGreater(result[125].heater_demand, 0)

    def test_csv_replaces_source_with_same_public_interface(self):
        csv_program = TemperatureProgram.from_csv(Path(__file__).with_name("temperature_program.csv"))
        inline_program = TemperatureProgram(((0, 45), (400, 22)))
        self.assertEqual(self.simulate(csv_program, Thermometer(1)),
                         self.simulate(inline_program, Thermometer(1)))

    def test_actuator_and_model_are_independently_replaceable(self):
        program = TemperatureProgram(((0, 45),))
        zero_heat = self.simulate(program, Thermometer(1), actuator=lambda demand, dt: 0)
        self.assertEqual(zero_heat[-1].next_temperature_c, 20)
        self.assertGreater(zero_heat[-1].heater_demand, 0)
        # 固定功率对比热容，避免闭环控制在不同时间收小功率造成混淆。
        def constant_demand(target, measured):
            return 0.25

        def open_loop(plant):
            return list(run(program, constant_demand, Thermometer(1), Heater(),
                            plant, steps=120, dt_s=0.2))

        higher_mass = open_loop(ThermalMass(heat_capacity_j_per_c=200))
        nominal = open_loop(ThermalMass())
        self.assertTrue(all(a.heater_demand == 0.25 for a in nominal))
        self.assertEqual([a.heater_w for a in higher_mass], [a.heater_w for a in nominal])
        self.assertLess(higher_mass[-1].next_temperature_c, nominal[-1].next_temperature_c)

    def test_rejects_bad_program(self):
        for entries in ((), ((1, 45),), ((0, 45), (0, 22)), ((0, float("nan")),)):
            with self.subTest(entries=entries), self.assertRaises(ValueError):
                TemperatureProgram(entries)


if __name__ == "__main__":
    unittest.main()
