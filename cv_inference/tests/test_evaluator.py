"""Unit tests for cv_eval metrics and evaluation logic."""

import unittest

try:
    from cv_eval.evaluator import calculate_metrics
except ModuleNotFoundError:
    calculate_metrics = None


@unittest.skipIf(calculate_metrics is None, "cv_eval package is not bundled in this repo")
class TestCVEvaluator(unittest.TestCase):
    def test_calculate_metrics_perfect(self):
        y_true = ["cylinder", "rectangular_box", "triangular_prism"]
        y_pred = ["cylinder", "rectangular_box", "triangular_prism"]
        metrics = calculate_metrics(y_true, y_pred)

        self.assertEqual(metrics["overall_accuracy"], 1.0)
        self.assertEqual(metrics["macro_f1"], 1.0)
        self.assertEqual(metrics["confusion_matrix"]["matrix"], [
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
        ])

    def test_calculate_metrics_with_misclassifications(self):
        y_true = ["cylinder", "cylinder", "rectangular_box", "triangular_prism"]
        y_pred = ["cylinder", "rectangular_box", "rectangular_box", "triangular_prism"]
        metrics = calculate_metrics(y_true, y_pred)

        self.assertEqual(metrics["overall_accuracy"], 0.75)
        # Cylinder: 1 TP, 0 FP, 1 FN -> prec=1.0, rec=0.5, f1=0.6667
        cyl = metrics["per_class"]["cylinder"]
        self.assertEqual(cyl["precision"], 1.0)
        self.assertEqual(cyl["recall"], 0.5)
        self.assertAlmostEqual(cyl["f1_score"], 0.6667, places=4)


if __name__ == "__main__":
    unittest.main()
