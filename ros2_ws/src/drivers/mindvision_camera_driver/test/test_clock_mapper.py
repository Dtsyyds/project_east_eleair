from mindvision_camera_driver.buffer import copy_uint8_buffer
from mindvision_camera_driver.clock_mapper import DeviceClockMapper

import ctypes
import pytest


def test_maps_device_spacing_into_ros_epoch():
    mapper = DeviceClockMapper()
    first = mapper.map(100, 5_000_000_000)
    second = mapper.map(130, 9_000_000_000)
    assert first == 5_000_000_000
    assert second - first == 3_000_000


def test_unwraps_32_bit_counter():
    mapper = DeviceClockMapper()
    first = mapper.map(0xFFFFFFF0, 10_000_000_000)
    second = mapper.map(0x00000010, 10_010_000_000)
    assert second - first == 32 * mapper.TICK_NS


def test_small_out_of_order_value_does_not_fake_wrap():
    mapper = DeviceClockMapper()
    first = mapper.map(1000, 20_000_000_000)
    assert first == 20_000_000_000
    try:
        mapper.map(999, 20_000_000_000)
    except ValueError as exc:
        assert "non-monotonic" in str(exc)
    else:
        raise AssertionError("small device-tick regression must be rejected")


def test_copies_native_frame_into_ros_uint8_array():
    source = (ctypes.c_ubyte * 4)(1, 2, 254, 255)
    copied = copy_uint8_buffer(ctypes.addressof(source), 4)
    assert copied.typecode == "B"
    assert copied.tolist() == [1, 2, 254, 255]


def test_confirmed_reset_recovers_real_field_tick_sequence():
    mapper = DeviceClockMapper()
    old = mapper.map(4068633, 1_000_000_000_000)
    for raw, now in [(38876, 1_010_000_000_000), (40083, 1_010_120_700_000)]:
        with pytest.raises(ValueError):
            mapper.map(raw, now)
    recovered = mapper.map(41289, 1_010_241_300_000)
    assert recovered == 1_010_241_300_000 > old
    assert mapper.epoch == 2 and mapper.reset_count == 1
    assert mapper.map(42496, 1_010_400_000_000) - recovered == 120_700_000


def test_one_late_frame_does_not_reanchor_or_reset():
    mapper = DeviceClockMapper()
    old = mapper.map(100000, 1_000_000_000_000)
    with pytest.raises(ValueError):
        mapper.map(100, 1_000_100_000_000)
    assert mapper.map(101000, 1_000_200_000_000) == old + 100_000_000
    assert mapper.epoch == 1 and mapper.reset_count == 0


def test_duplicates_cannot_confirm_reset():
    mapper = DeviceClockMapper()
    mapper.map(100000, 1_000_000_000_000)
    for _ in range(5):
        with pytest.raises(ValueError):
            mapper.map(100, 1_000_100_000_000)
    assert mapper.reset_count == 0


def test_reset_does_not_mask_host_clock_reversal():
    mapper = DeviceClockMapper()
    mapper.map(100000, 1_000_000_000_000)
    for raw in [100, 200, 300]:
        with pytest.raises(ValueError):
            mapper.map(raw, 900_000_000_000)
    assert mapper.reset_count == 0
    assert mapper.map(400, 1_001_000_000_000) == 1_001_000_000_000
