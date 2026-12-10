import copy,unittest
from contextlib import nullcontext
from unittest.mock import Mock
from collection.can_setup import ensure_can

def state(up=True,bitrate=1000000,can_state='ERROR-ACTIVE',ctrlmode=None):
    data=dict(state=can_state,bittiming={'bitrate':bitrate})
    if ctrlmode is not None:data['ctrlmode']=ctrlmode
    return dict(ifname='can1',flags=['UP','LOWER_UP'] if up else ['NOARP'],
                operstate='UP' if up else 'DOWN',linkinfo=dict(info_kind='can',info_data=data))

class CanSetupTests(unittest.TestCase):
    def call(self,rows,**kw):
        self.activate=Mock();self.inspect=Mock(side_effect=rows);self.messages=[]
        return ensure_can('can1',inspect=self.inspect,activate=self.activate,
                          owner=lambda name:nullcontext(),report=self.messages.append,**kw)
    def test_ready_interface_is_read_once_without_sudo_or_reconfiguration(self):
        result=self.call([state()]);self.assertFalse(result['activated'])
        self.activate.assert_not_called();self.assertEqual(self.inspect.call_count,1)
    def test_reboot_down_interface_is_activated_and_verified(self):
        result=self.call([state(False,None,'STOPPED'),state(False,None,'STOPPED'),state()])
        self.assertTrue(result['activated']);self.activate.assert_called_once_with('can1')
    def test_changed_state_under_lock_is_reread_without_duplicate_activation(self):
        result=self.call([state(False,None,'STOPPED'),state()])
        self.assertFalse(result['activated']);self.activate.assert_not_called()
    def test_existing_wrong_bitrate_listen_only_or_bus_off_is_not_reset(self):
        for row in [state(bitrate=500000),state(ctrlmode=['LISTEN-ONLY']),state(can_state='BUS-OFF')]:
            with self.subTest(row=row),self.assertRaises(ValueError):self.call([row])
            self.activate.assert_not_called()
    def test_activation_does_not_claim_success_if_interface_stays_down(self):
        down=state(False,None,'STOPPED')
        with self.assertRaisesRegex(ValueError,'仍未启用'):self.call([down,down,down])
    def test_check_only_never_activates(self):
        with self.assertRaisesRegex(ValueError,'未启用'):self.call([state(False,None,'STOPPED')],allow_activate=False)
        self.activate.assert_not_called()
    def test_locked_interface_never_changes_link(self):
        def busy(_):raise BlockingIOError('owned')
        activate=Mock()
        with self.assertRaisesRegex(ValueError,'占用'):
            ensure_can('can1',inspect=lambda _:state(False,None,'STOPPED'),activate=activate,owner=busy,report=lambda _:None)
        activate.assert_not_called()
    def test_non_can_device_and_invalid_interface_name_are_rejected(self):
        row=state();row['linkinfo']['info_kind']='ether'
        with self.assertRaisesRegex(ValueError,'CAN'):self.call([row])
        inspect=Mock()
        with self.assertRaises(ValueError):ensure_can('can1; echo wrong',inspect=inspect)
        inspect.assert_not_called()
    def test_missing_interface_reports_configuration_without_guessing_another(self):
        from collection.can_setup import read_link
        with self.assertRaisesRegex(ValueError,'can1.*不存在'):
            read_link('can1',runner=Mock(return_value=Mock(returncode=1,stdout='',stderr='does not exist')))

if __name__=='__main__':unittest.main()
