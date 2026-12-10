import unittest
from tools.core.rpgo_gui_log import LoopLog


class LoopLogTest(unittest.TestCase):
    def test_registration_pass_is_not_graph_acceptance(self):
        log = LoopLog()
        log.append('Query 3700 <- 730 accepted overlap=0.8 current=0.9 graph=not_selected')
        self.assertEqual((log.accepted, log.rejected), (0, 1))
        self.assertIn('PCM', log.entries[-1].text('zh'))
        log.append('Query 3701 <- 731 low_overlap overlap=0.1 current=0.2 graph=not_selected')
        self.assertIn('内点数', log.entries[-1].text('zh'))
        self.assertEqual(log.entries[-1].kind, 'rejected')

    def test_pair_counts_are_unique_and_final_counts_are_authoritative(self):
        log = LoopLog()
        line = 'Query 3700 <- 730 accepted overlap=0.8 current=0.9 graph=selected'
        log.append(line); log.append(line)
        self.assertEqual(log.accepted, 1)
        log.append('Query 3701 <- 731 accepted overlap=0.8 current=0.9 graph=selected')
        log.finalize({'new_final_selected_loops': 1, 'final_active_loops': 85, 'query_outcomes': {'graph_selected': 2}})
        self.assertEqual((log.accepted, log.final_new, log.final_total), (2, 1, 85))

    def test_progress_is_not_a_rejection_and_history_is_bounded(self):
        log = LoopLog()
        for i in range(60):
            log.append(f'Progress {i}/60 query={i}')
        self.assertEqual((log.accepted, log.rejected, len(log.entries)), (0, 0, 50))

    def test_query_diagnostics_distinguish_retrieval_from_registration(self):
        log = LoopLog()
        log.append('QueryStatus query=4660 reason=outside_optimized_radius')
        log.append('QueryStatus query=4661 reason=descriptor_threshold')
        self.assertIn('帧 4661 · 无候选通过描述子评分', log.entries[-1].text('zh'))
        self.assertEqual((log.accepted, log.rejected), (0, 0))
        self.assertIn('1 · 优化轨迹检索半径内无候选', log.query_summary('zh'))
        log.append('Query 4662 <- 160 low_overlap overlap=0.1 current=0.2 graph=not_selected')
        log.append('QueryStatus query=4662 reason=registration_rejected')
        self.assertIn('1 · 重叠率或内点数未达到阈值', log.query_summary('zh'))
        log.finalize({'new_final_selected_loops': 0, 'final_active_loops': 171,
                      'query_outcomes': dict(log.query_outcomes)})
        self.assertIn('Diagnostics (3 frames checked)', log.query_summary('en'))


if __name__ == '__main__':
    unittest.main()
