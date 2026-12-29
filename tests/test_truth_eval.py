import os
import sys
import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from evaluation.truth_eval import reachable_floor, truth_file_of, visible_wall_scores  # noqa: E402


def _grid(*cells):
    g = np.zeros((40, 40), np.float32)
    for rows, cols in cells:
        g[rows, cols] = 5.0
    return g


def test_unseen_wall_does_not_lower_visible_wall_recall():
    seen, unseen = (10, slice(5, 30)), (30, slice(5, 30))
    truth = _grid(seen, unseen) > 0
    s = visible_wall_scores(truth, ref=_grid(seen), slam=_grid(seen))
    assert s["recall"] == 1.0 and s["precision"] == 1.0 and s["f1_score"] == 1.0
    assert s["visible_wall_cells"] == 25 and s["all_wall_cells"] == 50


def test_visible_wall_scores_use_10_cm():
    wall = (10, slice(5, 30))
    truth = _grid(wall) > 0
    near = visible_wall_scores(truth, ref=_grid(wall), slam=_grid((12, slice(5, 30))))   # 10 cm off
    far = visible_wall_scores(truth, ref=_grid(wall), slam=_grid((13, slice(5, 30))))    # 15 cm off
    assert near["precision"] == 1.0 and near["recall"] == 1.0
    assert far["precision"] == 0.0 and far["recall"] == 0.0


def test_floor_behind_a_gap_narrower_than_the_body_is_not_reachable():
    walls = np.zeros((40, 40), bool)
    walls[:, 20] = True
    walls[18:23, 20] = False              # 5 cells = 25 cm gap; a body with 15 cm clearance needs more than 30 cm
    inside = np.ones((40, 40), bool)
    reach = reachable_floor(walls, inside, start=(10, 10), clearance_cells=3)
    assert reach[10, 10] and not reach[:, 24:].any()      # nothing deeper than one body radius behind the wall
    assert reach[10, 19]                  # floor touching the wall is covered by the body, so it counts
    walls[15:26, 20] = False              # 55 cm gap: the far side now counts
    assert reachable_floor(walls, inside, start=(10, 10), clearance_cells=3)[10, 30]


def test_rescoring_a_run_keeps_the_scene_it_was_scored_against(tmp_path):
    # Re-scoring a scene 2 run from the command line used the scene 1 truth file.
    scene2 = "evaluation/data/scene_truth_searchrescuescene.json"
    (tmp_path / "truth_eval.json").write_text('{"scene": "%s"}' % scene2)
    assert truth_file_of(str(tmp_path)) == scene2
    assert truth_file_of(str(tmp_path / "new_run")) == "evaluation/data/scene_truth.json"
