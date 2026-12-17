"""The Pi's copy of the control table must match the firmware's, byte for byte."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))


def test_copies_identical():
    pi = open(os.path.join(HERE, '..', 'crawler', 'control_table.py')).read()
    fw = open(os.path.join(HERE, '..', '..', 'stm32f405', 'control_table.py')).read()
    assert pi == fw, 'copy stm32f405/control_table.py to python/crawler/control_table.py'


def test_sensor_block_layout():
    import struct
    from crawler import control_table as ct
    assert struct.calcsize(ct.SENSOR_BLOCK_FORMAT) == ct.SENSOR_BLOCK_LENGTH
    assert ct.SENSOR_BLOCK_START + ct.SENSOR_BLOCK_LENGTH <= ct.TABLE_SPEED_LIMIT
    assert ct.TABLE_SIZE <= ct.URC_RX
