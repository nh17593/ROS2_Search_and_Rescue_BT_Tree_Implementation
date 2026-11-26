import unittest

from midterm.bt.algorithms import ReportRecord, choose_canonical_report


def report(robot, stamp, x=1.0, mission="m"):
    return ReportRecord(mission, robot, stamp, x, 2.0)


class ReportArbitrationTests(unittest.TestCase):
    def test_earliest_report_wins(self):
        selected = choose_canonical_report(report("robot2", 20), report("robot1", 10), 1.0)
        self.assertEqual(selected.reporter_id, "robot1")

    def test_robot_id_breaks_timestamp_tie(self):
        selected = choose_canonical_report(report("robot2", 10), report("robot1", 10), 1.0)
        self.assertEqual(selected.reporter_id, "robot1")

    def test_inconsistent_or_other_mission_report_is_ignored(self):
        first = report("robot1", 20)
        self.assertEqual(choose_canonical_report(first, report("robot2", 10, x=5.0), 1.0), first)
        self.assertEqual(choose_canonical_report(first, report("robot2", 10, mission="other"), 1.0), first)
