import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch

from collection.sdk_contract import check_transmit_results,create_interface,SDK_VERSION


class SendResultTests(unittest.TestCase):
    def test_sdk_wrapper_preserves_the_real_can_down_reason(self):
        def constructor(*args,**kwargs):
            try:raise RuntimeError('CAN port can1 is not UP.')
            except RuntimeError:raise ConnectionError("['can1' Interface __init__ ERROR]")
        with patch.dict('sys.modules',{'piper_sdk':SimpleNamespace(C_PiperInterface_V3=constructor)}), \
             patch('importlib.metadata.version',return_value=SDK_VERSION):
            with self.assertRaisesRegex(ConnectionError,'can1 is not UP.*scripts/start.sh'):
                create_interface('can1')
    def test_sdk_send_failure_propagates_to_stop_policy(self):
        bus=SimpleNamespace(CAN_STATUS=SimpleNamespace(SEND_MESSAGE_SUCCESS=1),
                            SendCanMessage=Mock(return_value=2))
        check_transmit_results(bus)
        with self.assertRaises(OSError):bus.SendCanMessage(0x155,b'\x00'*8)

    def test_success_is_preserved_and_sent_once(self):
        original=Mock(return_value=1)
        bus=SimpleNamespace(CAN_STATUS=SimpleNamespace(SEND_MESSAGE_SUCCESS=1),
                            SendCanMessage=original)
        check_transmit_results(bus)
        self.assertEqual(bus.SendCanMessage(0x471,b'\x07\x02'+b'\x00'*6),1)
        original.assert_called_once()
