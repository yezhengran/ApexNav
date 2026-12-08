"""Hokuyo metadata protocol tests: no real serial device or CAN."""
import contextlib
import io
import json
import unittest
from unittest.mock import patch
from real_world_test_example import urg_identify as urg


def line(value):
    return value+bytes([(sum(value)&0x3f)+0x30])


def metadata_line(value):
    return value+b';'+bytes([(sum(value)&0x3f)+0x30])


class TestUrgIdentify(unittest.TestCase):
    def test_metadata_checksums_and_serial_redaction(self):
        packet=b'VV\n00P\n'+metadata_line(b'PROD:URG-04LX')+b'\n'+metadata_line(b'SERI:local-id')+b'\n\n'
        self.assertEqual(urg.decode_response(b'VV',packet),{'PROD':'URG-04LX'})
        self.assertEqual(urg.decode_response(b'SCIP2.0',b'SCIP2.0\n0\n\n'),{})
        self.assertEqual(urg.decode_response(b'SCIP2.0',b'SCIP2.0\n00P\n\n'),{})

    def test_corrupt_truncated_wrong_echo_and_error_are_rejected(self):
        for packet in (b'PP\n00P\n\n',b'VV\n00Q\n\n',b'VV\n00P\n',
                       b'VV\n'+line(b'0I')+b'\n\n',b'VV\n00P\n'+metadata_line(b'bad-field')+b'\n\n'):
            with self.subTest(packet=packet), self.assertRaises(ValueError):
                urg.decode_response(b'VV',packet)

    def test_scip2_switch_rejection_can_continue_to_metadata(self):
        packet = b'SCIP2.0\n'+line(b'0E')+b'\n\n'
        self.assertEqual(urg.decode_response(b'SCIP2.0', packet),
                         {'switch_command_status': '0E'})
        # A switch rejection never licenses an error in an information query.
        for command in (b'VV', b'PP', b'II'):
            with self.subTest(command=command), self.assertRaisesRegex(ValueError, 'status 0E'):
                urg.decode_response(command, command+b'\n'+line(b'0E')+b'\n\n')

    def test_switch_compatibility_still_checks_checksum_echo_and_shape(self):
        for packet in (b'SCIP2.0\n0E0\n\n', b'VV\n'+line(b'0E')+b'\n\n',
                       b'SCIP2.0\n'+line(b'0E')+b'\n'+line(b'extra:field;')+b'\n\n',
                       b'SCIP2.0\n'+line(b'0I')+b'\n\n'):
            with self.subTest(packet=packet), self.assertRaises(ValueError):
                urg.decode_response(b'SCIP2.0', packet)

    def test_manufacturer_information_vectors(self):
        # Literal vectors from Hokuyo's SCIP2.0 specification / URG Network
        # examples. Do not synthesize these checksums using the parser's rule.
        # https://www.hokuyo-aut.jp/dl/URG_SCIP20_1491897295.pdf pp.20-22
        # https://sourceforge.net/p/urgnetwork/wiki/scip_status_en/
        packets = {
            b'VV': (b'VV\n00P\nPROT:SCIP 2.0;N\n\n', {'PROT': 'SCIP 2.0'}),
            b'PP': (b'PP\n00P\nDMIN:20;4\nDMAX:5600;_\nAMIN:44;7\n'
                    b'AMAX:725;o\nAFRT:384;6\nSCAN:600;e\n\n',
                    {'DMIN': '20', 'DMAX': '5600', 'AMIN': '44',
                     'AMAX': '725', 'AFRT': '384', 'SCAN': '600'}),
            b'II': (b'II\n00P\nLASR:OFF;7\nMESM:IDLE;:\n\n',
                    {'LASR': 'OFF', 'MESM': 'IDLE'}),
        }
        for command, (packet, expected) in packets.items():
            with self.subTest(command=command):
                self.assertEqual(urg.decode_response(command, packet), expected)

    def test_including_separator_in_checksum_and_corrupt_fields_are_rejected(self):
        for command in (b'VV', b'PP', b'II'):
            for value in (b'PROT:SCIP 2.0;I', b'PROT:SCIP 2.0;M', b'PROT:SCIP 2.0N'):
                packet = command+b'\n00P\n'+value+b'\n\n'
                with self.subTest(packet=packet), self.assertRaisesRegex(
                        ValueError, command.decode()+' metadata line 1'):
                    urg.decode_response(command, packet)

    def test_error_context_does_not_disclose_serial_data(self):
        with self.assertRaisesRegex(ValueError, 'VV metadata line 1') as caught:
            urg.decode_response(b'VV', b'VV\n00P\nSERI:private-device-serial;!\n\n')
        self.assertNotIn('private-device-serial', str(caught.exception))
        with self.assertRaisesRegex(ValueError, 'PP status'):
            urg.decode_response(b'PP', b'PP\n00Q\n\n')

    def test_fragmented_query_uses_same_metadata_checksum_rule(self):
        chunks = [b'PP\n0', b'0P\nDMIN:20;4\n', b'\n']
        with patch.object(urg.os, 'write', return_value=3) as write, \
             patch.object(urg.os, 'read', side_effect=chunks), \
             patch.object(urg.select, 'select', return_value=([99], [], [])), \
             patch.object(urg.time, 'monotonic', return_value=0):
            self.assertEqual(urg.query(99, b'PP', 6), {'DMIN': '20'})
        write.assert_called_once_with(99, b'PP\n')

    def test_scan_motor_reset_and_arbitrary_commands_cannot_be_sent(self):
        with patch.object(urg.os,'write') as write:
            for command in (b'BM',b'QT',b'MD0000072501001',b'GD0000072501',b'RS',b'CR00',b'SS115200',b'VV\nBM'):
                with self.subTest(command=command), self.assertRaises(ValueError):
                    urg.query(99,command,0)
        write.assert_not_called()

    def test_default_is_offline_and_error_is_structured(self):
        with patch.object(urg,'identify') as identify, contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(urg.main([]),0)
        identify.assert_not_called()
        self.assertFalse(json.loads(output.getvalue())['opens_device'])
        with patch.object(urg,'identify',side_effect=PermissionError('serial denied')), contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(urg.main(['--identify']),1)
        self.assertIn('PermissionError',json.loads(output.getvalue())['error'])


if __name__=='__main__': unittest.main()
