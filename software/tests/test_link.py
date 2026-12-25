"""The link hub without a robot: python3 -m unittest discover -s software/tests"""
import io
import os
import socket
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ratatron.link.hub import Hub


class ToolsThatLeave(unittest.TestCase):
    def test_a_tool_gone_before_its_answer(self):
        """Lines sent with no robot, by a tool that did not wait for the answers: the hub goes on."""
        hub = Hub.__new__(Hub)          # no server, no files
        hub.log, hub.t0, hub.port = io.StringIO(), time.monotonic(), None
        mine, tool = socket.socketpair()
        hub.clients = {mine: b''}
        tool.close()
        hub.from_client(mine, b'HOME\nSTART\n')
        self.assertEqual(hub.log.getvalue().count('not sent (no link)'), 2)
        mine.close()


if __name__ == '__main__':
    unittest.main()
