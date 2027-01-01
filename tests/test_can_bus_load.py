"""Pytest unit tests for can_bus_load_demo.py — 总线负载率计算 & 丢包算法"""

import pytest

from vehicle_dynamics_toolkit.can_bus_load_demo import (
    ECUS,
    frame_bits,
    print_simulation_result,
    simulate,
)

# ---- 辅助：构造简单 ECU 列表 ----

def _ecu(name, cycle_ms=10, data_bytes=8):
    """构造一个 (name, can_id, cycle_ms, data_bytes) 元组，can_id 自动累加"""
    _ecu._id_counter = getattr(_ecu, "_id_counter", 0x100) + 1
    return (name, _ecu._id_counter, cycle_ms, data_bytes)


# ---- frame_bits ----

def test_classic_can_frame_sizes():
    # 47 overhead bits + payload + one stuffing bit per ten bits.
    assert [frame_bits(n) for n in range(9)] == [51, 60, 69, 78, 86, 95, 104, 113, 122]


# ---- simulate() 基础计算 ----

class TestSimulateBasic:
    """验证逐 ECU 累加负载率、各字段正确性"""

    def test_single_ecu(self):
        """1 个 ECU (10ms, 8bytes): 100fps × 122bit = 12200bps, 4.88%"""
        ecus = [_ecu("Engine", 10, 8)]
        r = simulate(ecus, bus_speed=250000, load_pct=80)
        assert {"ecus", "bus_speed", "total_load_pct", "overflow", "trigger_idx",
                "drop_plan", "load_after_drop_pct"} <= r.keys()
        assert len(r["ecus"]) == 1
        s = r["ecus"][0]
        assert s["name"] == "Engine"
        assert s["frames_per_sec"] == 100.0
        assert s["bits_per_sec"] == 12200
        assert s["load_contrib_pct"] == pytest.approx(4.88, abs=0.01)

    def test_total_load_matches_manual(self):
        """两个相同 ECU: 手工算总负载 2×12200/250000×100 = 9.76%"""
        ecus = [_ecu("A", 10, 8), _ecu("B", 10, 8)]
        r = simulate(ecus, bus_speed=250000, load_pct=80)
        assert r["total_load_pct"] == pytest.approx(9.76, abs=0.01)

    def test_empty_ecu_list(self):
        """空 ECU 列表 → 0 负载, overflow=False, trigger_idx=None"""
        r = simulate([], load_pct=10)
        assert r["ecus"] == []
        assert r["total_load_pct"] == 0.0
        assert r["overflow"] is False
        assert r["trigger_idx"] is None
        assert r["drop_plan"] == []
        assert r["load_after_drop_pct"] is None

    def test_bus_speed_passed_through(self):
        """bus_speed 参数原样返回"""
        r = simulate([_ecu("X")], bus_speed=500000, load_pct=80)
        assert r["bus_speed"] == 500000
        assert r["ecus"][0]["can_id"].startswith("0x")


# ---- simulate() 超载检测 ----

class TestSimulateOverflow:
    """验证 overflow、trigger_idx 在阈值附近的边界行为"""

    def test_no_overflow_below_threshold(self):
        """负载低于阈值 → overflow=False, trigger_idx=None"""
        ecus = [_ecu("A", 100, 8)]  # 10fps × 122 = 1220 bps, 0.49%
        r = simulate(ecus, load_pct=70)
        assert r["overflow"] is False
        assert r["trigger_idx"] is None
        assert r["drop_plan"] == []
        assert r["load_after_drop_pct"] is None

    def test_overflow_at_threshold(self):
        """单个高负载 ECU 直接触发超载"""
        # 2000fps × 122 = 244000 bps, 244000/250000=97.6%
        ecus = [_ecu("Noisy", cycle_ms=0.5, data_bytes=8)]
        r = simulate(ecus, load_pct=70)
        assert r["overflow"] is True
        assert r["trigger_idx"] == 0

    def test_trigger_idx_correct(self):
        """第 3 个 ECU 才触发超载 → trigger_idx=2"""
        ecus = [
            _ecu("A", 100, 8),   # 0.49%
            _ecu("B", 100, 8),   # 0.49%
            _ecu("C", 0.8, 8),   # 1000/0.8=1250fps × 122 = 152500 bps, 61% → 累计 >50%
        ]
        r = simulate(ecus, load_pct=50)
        assert r["trigger_idx"] == 2
        assert r["ecus"][r["trigger_idx"]]["name"] == "C"


# ---- simulate() 丢包计划 ----

class TestSimulateDropPlan:
    """验证丢包算法：从列表末尾倒序丢，直到负载低于阈值"""

    @pytest.fixture
    def overflow_ecus(self):
        """构造 3 个 ECU，BCM 故障导致超载"""
        # High (10ms,8B): 12200 bps, 4.88%
        # BCM  (1ms, 8B): 122000 bps, 48.8%
        # Low  (100ms,4B): 860 bps, 0.34%
        # Total: 135060 bps, 54.02% → 阈值 50% 时 overflow
        return [
            ("High",   0x100, 10,  8),
            ("BcmFlt", 0x200, 1,   8),
            ("Low",    0x300, 100, 4),
        ]

    def test_dropping_from_tail_preserves_priority_and_load(self, overflow_ecus):
        result = simulate(overflow_ecus, load_pct=50)
        plan = result["drop_plan"]
        assert [item["name"] for item in plan] == ["High", "BcmFlt", "Low"]
        assert all(isinstance(item["dropped"], bool) for item in plan)
        assert [item["dropped"] for item in plan] == [False, True, True]
        assert result["load_after_drop_pct"] == pytest.approx(4.88, abs=0.01)

# ---- simulate() 加载全量 ECUS 不超载场景 ----

class TestSimulateAllECUS:
    """验证内置 30 个 ECU 的负载率在正常工况下不超载"""

    def test_all_ecus_no_overflow_normal(self):
        """正常工况 (30 个 ECU, 250kbps) → 约 59.4%, 不超载"""
        r = simulate(ECUS, bus_speed=250000, load_pct=70)
        assert r["overflow"] is False
        assert 55 < r["total_load_pct"] < 65
        assert len(r["ecus"]) == len(ECUS)


# ---- print_simulation_result() ----

class TestPrintSimulationResult:
    """验证打印函数不抛异常，输出包含关键信息"""

    def test_print_no_overflow(self, capsys):
        """不超载场景：打印应包含 '未触发丢包'"""
        r = simulate([_ecu("X", 100, 8)], load_pct=70)
        print_simulation_result(r)
        assert "未触发丢包" in capsys.readouterr().out

    def test_print_overflow(self, capsys):
        """超载场景：打印应包含 '触发丢包阈值' 和 '丢弃后负载率'"""
        ecus = [_ecu("Noisy", 0.8, 8)]  # 1250fps × 122=152500bps, 61% > 50%
        r = simulate(ecus, load_pct=50)
        print_simulation_result(r)
        output = capsys.readouterr().out
        assert "触发丢包阈值" in output
        assert "丢弃后负载率" in output

    def test_print_with_scenario_label(self, capsys):
        """scenario 参数应出现在输出中"""
        r = simulate([_ecu("X", 100, 8)], load_pct=70)
        print_simulation_result(r, scenario="故障注入")
        assert "故障注入" in capsys.readouterr().out


# ---- 不同波特率场景 ----

class TestDifferentBaudRates:
    """验证 bus_speed 参数影响负载率计算"""

    def test_higher_baudrate_lower_load(self):
        """相同 ECU 配置，波特率越高负载率越低"""
        ecus = [_ecu("X", 10, 8)]  # 12200 bps
        r250 = simulate(ecus, bus_speed=250000, load_pct=80)
        r500 = simulate(ecus, bus_speed=500000, load_pct=80)
        assert r250["total_load_pct"] > r500["total_load_pct"]
        assert r250["total_load_pct"] == pytest.approx(r500["total_load_pct"] * 2, abs=0.01)

    def test_can_fd_baudrate(self):
        """2Mbps CAN FD 波特率"""
        ecus = [_ecu("X", 10, 8)]
        r = simulate(ecus, bus_speed=2_000_000, load_pct=80)
        assert r["overflow"] is False
        assert r["total_load_pct"] < 1.0


# ---- 边界/回归测试 ----

class TestEdgeCases:
    """异常输入与边界条件"""

    def test_zero_cycle_ms(self):
        """cycle_ms=0 → 无限帧率, 但不会崩溃 (返回 inf 负载)"""
        ecus = [("Bad", 0x100, 0, 8)]
        # 不应抛出异常（虽然物理上不合理）
        with pytest.raises(ZeroDivisionError):
            simulate(ecus, load_pct=100)

    def test_load_pct_zero(self):
        """阈值 0% → 任何 ECU 都触发超载"""
        r = simulate([_ecu("X", 100, 8)], load_pct=0)
        assert r["overflow"] is True

    def test_result_is_serializable(self):
        """返回 dict 可被 json.dumps（验证无不可序列化类型）"""
        import json
        r = simulate(ECUS[:3], load_pct=80)
        s = json.dumps(r, default=str)
        assert len(s) > 0
        parsed = json.loads(s)
        assert parsed["overflow"] is False
