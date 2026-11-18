"""test_simulator_session.py: check CoppeliaSim startup readiness.

Author: Gustavo Ferreira Dias
Date:   Nov 18, 2026
"""

from unittest import TestCase
from unittest.mock import Mock, patch

import zmq

from uav_map_sharing import simulator_session


class SessionStartupTests(TestCase):
    """Distinguish a listening TCP socket from a working simulator API."""

    def test_exit_after_port_opens_is_reported_during_startup(self) -> None:
        """Fail startup when the simulator exits before the first RPC reply.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Exercise the interval between binding the port and serving RPC.
        @param self - test case
        """
        process = Mock()
        process.poll.side_effect = [None, 0]
        probe = Mock()
        probe.call.side_effect = zmq.Again()
        with (
            patch.object(simulator_session, "_server_is_open", return_value=True),
            patch.object(simulator_session, "RemoteAPIClient", return_value=probe),
            self.assertRaisesRegex(RuntimeError, "exited before answering"),
        ):
            simulator_session._wait_for_server(process, 1.0)
        probe.call.assert_called_once_with("sim.getSimulationState", [])
        probe.socket.close.assert_called_once()
        probe.context.term.assert_called_once()
