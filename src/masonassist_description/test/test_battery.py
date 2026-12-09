import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from battery_core import CFG, Battery, ChargePolicy, job_energy_wh, route_length  # noqa: E402


def test_idle_drain_is_idle_power_over_time():
    b = Battery(1.0)
    b.update(3600.0, 0.0, 0.0, charging=False)
    assert b.soc == pytest.approx(1.0 - CFG['idle_w'] / CFG['capacity_wh'])


def test_driving_costs_more_with_payload():
    empty, loaded = Battery(1.0), Battery(1.0)
    empty.update(1.0, 100.0, 0.0, charging=False)
    loaded.update(1.0, 100.0, 50.0, charging=False)
    assert loaded.soc < empty.soc < 1.0


def test_charging_fills_and_stops_at_full():
    b = Battery(0.5)
    b.update(3600.0, 0.0, 0.0, charging=True)       # 480 W in, 40 W idle out, for an hour
    assert b.soc == pytest.approx(0.5 + (CFG['charge_w'] - CFG['idle_w']) / CFG['capacity_wh'])
    b.update(10 * 3600.0, 0.0, 0.0, charging=True)
    assert b.soc == 1.0


def test_charge_speedup_scales_charging_only():
    slow, fast = Battery(0.2), Battery(0.2)
    slow.update(60.0, 0.0, 0.0, charging=True)
    fast.update(60.0, 0.0, 0.0, charging=True, charge_speedup=60.0)
    assert fast.soc - 0.2 > 50 * (slow.soc - 0.2)


def test_soc_never_negative():
    b = Battery(0.01)
    b.update(3600.0, 1000.0, 50.0, charging=False)
    assert b.soc == 0.0


def test_route_length():
    assert route_length((0.0, 0.0), [(3.0, 4.0), (3.0, 0.0)]) == pytest.approx(9.0)


def test_job_energy_counts_driving_dwell_and_payload():
    base = job_energy_wh(10.0, 20.0, 6.0, 0.0)
    expected = 30.0 * CFG['wh_per_m'] + CFG['idle_w'] * (30.0 / CFG['est_speed_mps'] + 6.0) / 3600.0
    assert base == pytest.approx(expected)
    assert job_energy_wh(10.0, 20.0, 6.0, 50.0) == pytest.approx(base + 10.0 * 50.0 * CFG['wh_per_m_per_kg'])


def test_policy_start_charge_resume_return():
    p = ChargePolicy()
    wh_per_pct = CFG['capacity_wh'] / 100.0
    assert p.can_start(0.50, 5 * wh_per_pct)            # ends at 45 %
    assert not p.can_start(0.22, 5 * wh_per_pct)        # would end at 17 % < 20 % reserve
    assert p.can_start(0.25, 5 * wh_per_pct)            # ends exactly at the reserve
    assert not p.charged(0.79) and p.charged(0.80)
    assert p.must_return(0.099) and not p.must_return(0.10)
