"""Unit tests for fault injection specs, health thresholds, and recovery invariants."""

from fault_injection.fault_injector_node import (
    DOMAIN_DEFAULT_TOPIC,
    PRESET_SCENARIOS,
    VALID_MODES_BY_DOMAIN,
)
from robot_interfaces.msg import FaultSpec, HealthStatus, RecoveryDirective, SensorHealth


def test_all_six_fault_domains_supported():
    expected_domains = {
        FaultSpec.DOMAIN_LIDAR,
        FaultSpec.DOMAIN_ENCODER,
        FaultSpec.DOMAIN_WHEEL_SLIP,
        FaultSpec.DOMAIN_IMU,
        FaultSpec.DOMAIN_BATTERY,
        FaultSpec.DOMAIN_COMM,
    }
    assert set(VALID_MODES_BY_DOMAIN.keys()) == expected_domains
    assert set(DOMAIN_DEFAULT_TOPIC.keys()) == expected_domains
    for domain, topic in DOMAIN_DEFAULT_TOPIC.items():
        assert topic.startswith('/sensors/'), f'{domain} must target isolated /sensors/* bus'


def test_multi_fault_presets_exist():
    for required in ('lidar_plus_slip', 'imu_plus_encoder', 'battery_plus_lidar'):
        assert required in PRESET_SCENARIOS
        assert len(PRESET_SCENARIOS[required]) >= 2


def test_health_and_sensor_condition_enums():
    assert HealthStatus.STATE_HEALTHY != HealthStatus.STATE_DEGRADED
    assert HealthStatus.STATE_CRITICAL != HealthStatus.STATE_RECOVERING
    conditions = {
        SensorHealth.CONDITION_OK,
        SensorHealth.CONDITION_STOPPED,
        SensorHealth.CONDITION_STALE,
        SensorHealth.CONDITION_INVALID,
        SensorHealth.CONDITION_PLAUSIBLE_UNRELIABLE,
        SensorHealth.CONDITION_WARNING,
    }
    assert len(conditions) == 6


def test_recovery_modes_complete():
    modes = {
        RecoveryDirective.MODE_NOMINAL,
        RecoveryDirective.MODE_DEGRADED_SPEED,
        RecoveryDirective.MODE_FALLBACK_LOCALIZATION,
        RecoveryDirective.MODE_RETURN_TO_DOCK,
        RecoveryDirective.MODE_SAFE_STOP,
        RecoveryDirective.MODE_MISSION_ABORT,
        RecoveryDirective.MODE_VERIFYING_RECOVERY,
    }
    assert len(modes) == 7
