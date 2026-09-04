import unittest

from tb3_mission.mission_manager import (
    TERMINAL_EXPLORATION_STATES,
)


class TestMissionPolicy(unittest.TestCase):
    def test_expected_terminal_states_are_declared(self):
        self.assertIn(
            'RUNTIME_REACHED',
            TERMINAL_EXPLORATION_STATES,
        )
        self.assertIn(
            'NO_REACHABLE_FRONTIERS',
            TERMINAL_EXPLORATION_STATES,
        )

    def test_running_is_not_terminal(self):
        self.assertNotIn(
            'RUNNING',
            TERMINAL_EXPLORATION_STATES,
        )


if __name__ == '__main__':
    unittest.main()
