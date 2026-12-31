"""@file test_gcs_status.py
@module LinkHub/地面站状态
@brief 模拟换机、旧回执迟到及无效测量，确认状态查询只读且不串用。
@frame 同 GsPilotPlan @units m、ms
"""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from server_fixture import LinkHubServerTest
from linkhub import gcs_control as gc


class StationStatus(LinkHubServerTest):
    def setUp(self):
        self.link = gc.GcsLink()
        self.enterContext(patch.object(self.service, 'gcs_link', self.link))
        self.board = Mock(protocol='anocom', port='A', running=True, _ser=object())
        self.enterContext(patch.object(self.service, 'core', self.board))
        self.board.request.side_effect = self.reply

    def reply(self, frame, want, **kwargs):
        return SimpleNamespace(payload=frame[6:10] + gc.RESP_STRUCT.pack(
            1, 99, 0, 0, 3, 0, 0, .2, 0, 0, 0, 0, -1)[4:])

    def status(self):
        return self.get('/api/gcs/status')['last']

    def test_altitude_source(self):
        from linkhub.core import display_altitude
        for bits, expected in ((None, 0), (0, None), (1, 5), (2, 0), (3, 0), (4, None)):
            with self.subTest(bits=bits):
                self.assertEqual(display_altitude(dict(alt_sta=bits, alt_fu_m=0, alt_bar_m=5)), expected)
        self.assertEqual(display_altitude(dict(alt_sta=3, alt_fu_m=float('nan'), alt_bar_m=2)), 2)

    def test_switch_board(self):
        self.link.execute(self.board, 'status')
        self.assertTrue(self.status()['armed'])
        self.service.core = Mock(protocol='anocom', port='B', running=True, _ser=object())
        self.assertIsNone(self.status())
        self.service.core.request.assert_not_called()

    def test_reopen_same_port(self):
        self.link.execute(self.board, 'status')
        self.board._ser = object()
        self.assertIsNone(self.status())

    def test_reconnect_during_request(self):
        def reconnect(*args, **kwargs):
            self.board._ser = object()
            return self.reply(*args, **kwargs)
        self.board.request.side_effect = reconnect
        with self.assertRaisesRegex(RuntimeError, '结果未知'):
            self.link.execute(self.board, 'status')
        self.assertIsNone(self.status())
        self.board.request.assert_called_once()

    def test_timeout_clears_previous(self):
        self.link.execute(self.board, 'status')
        self.board.request.side_effect = None
        self.board.request.return_value = None
        with self.assertRaises(TimeoutError):
            self.link.execute(self.board, 'status')
        self.assertIsNone(self.status())

    def test_expired_and_disconnected(self):
        with patch.object(gc, 'time', Mock(monotonic=Mock(return_value=1.))):
            self.link.execute(self.board, 'status')
        with patch.object(gc, 'time', Mock(monotonic=Mock(return_value=1.351))):
            self.assertIsNone(self.status())
        self.link.execute(self.board, 'status')
        self.board.running = False
        self.assertIsNone(self.status())

    def test_late_reply(self):
        def reorder(*args, **kwargs):
            self.board.request.side_effect = self.reply
            self.link.execute(self.board, 'status')
            return self.reply(*args, **kwargs)
        self.board.request.side_effect = reorder
        self.link.execute(self.board, 'status')
        self.assertEqual(self.status()['seq'], 2)

    def test_nonfinite_is_not_json_state(self):
        for i in range(6):
            values = [0.] * 6
            values[i] = float('nan')
            with self.subTest(i=i), self.assertRaises(ValueError):
                gc.parse_reply(gc.RESP_STRUCT.pack(1,99,1,0,8,0,0,*values))
