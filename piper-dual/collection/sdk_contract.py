"""Pinned official interface for the workstation's S-V1.9-0 firmware."""
SDK_VERSION = '0.7.0a1'
SDK_INTERFACE = 'C_PiperInterface_V3'
CAN_BITRATE = 1000000  # Official SDK protocol requirement, not a motion limit.


def create_interface(can_name, **options):
    from importlib.metadata import version
    from piper_sdk import C_PiperInterface_V3
    if version('piper-sdk') != SDK_VERSION:
        raise ValueError('现场接口要求 piper-sdk ' + SDK_VERSION + ' / V3')
    # Preserve measured negative near-zero values; never hide them by clamping.
    try:
        return C_PiperInterface_V3(can_name, start_sdk_joint_limit=False,
                                  start_sdk_gripper_limit=False, log_to_file=False,
                                  **options)
    except ConnectionError as exc:
        # The SDK wraps missing/down/wrong-bitrate errors in the same message.
        cause=exc;seen=set()
        while id(cause) not in seen:
            seen.add(id(cause));previous=cause.__cause__ or cause.__context__
            if previous is None:break
            cause=previous
        raise ConnectionError('CAN %s 初始化失败：%s。请先用 bash scripts/start.sh 准备 CAN；详细日志见 bridge.log'%(can_name,cause)) from exc


def check_transmit_results(bus):
    """The SDK logs send failures but does not raise them; expose failures upstream."""
    original = bus.SendCanMessage
    success = bus.CAN_STATUS.SEND_MESSAGE_SUCCESS

    def checked(ident, data):
        result = original(ident, data)
        if result != success:
            raise OSError('CAN 0x%03X 发送失败：%s' % (ident, result))
        return result

    bus.SendCanMessage = checked
