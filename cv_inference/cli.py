"""Command-line interface for SLAM_KLTN Computer Vision inference."""

import argparse
import json
import logging
import sys
from pathlib import Path
from typing import Any, Dict, List

from cv_inference.predictor import ShapeClassifier


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="SLAM_KLTN MobileNetV3-Small Shape Classifier CLI"
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "--image",
        "-i",
        type=str,
        help="Path to a single image file for inference.",
    )
    group.add_argument(
        "--input-dir",
        "-d",
        type=str,
        help="Path to a directory containing images for batch inference.",
    )

    parser.add_argument(
        "--checkpoint",
        "-c",
        type=str,
        default=None,
        help="Custom path to model checkpoint (.pth). Defaults to cv_inference/best_v3.pth.",
    )
    parser.add_argument(
        "--output-json",
        "-o",
        type=str,
        default=None,
        help="Path to save inference results as a JSON file.",
    )
    parser.add_argument(
        "--recursive",
        "-r",
        action="store_true",
        help="Recursively scan subdirectories when using --input-dir.",
    )
    parser.add_argument(
        "--device",
        type=str,
        default=None,
        choices=["cpu", "cuda"],
        help="Device to run inference on (default: auto-detect).",
    )
    parser.add_argument(
        "--no-letterbox",
        action="store_true",
        help="Disable letterbox padding and resize directly to 224x224.",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Enable debug logging output.",
    )
    return parser.parse_args()


def format_table(results: List[Dict[str, Any]]) -> str:
    """Format batch results into a clean ASCII table."""
    lines = []
    header = f"{'Image':<40} | {'Predicted Class':<18} | {'Conf':<6} | {'Cylinder':<8} | {'Rect_Box':<8} | {'Tri_Prism':<9} | {'Time(ms)':<8}"
    sep = "-" * len(header)
    lines.append(sep)
    lines.append(header)
    lines.append(sep)

    for res in results:
        img_name = Path(res["image_path"]).name if res["image_path"] else "unknown"
        if len(img_name) > 38:
            img_name = "..." + img_name[-35:]

        if not res["success"]:
            lines.append(
                f"{img_name:<40} | {'ERROR':<18} | {'-':<6} | {'-':<8} | {'-':<8} | {'-':<9} | {res['inference_time_ms']:<8.2f}"
            )
            continue

        probs = res["class_probabilities"]
        p_cyl = f"{probs.get('cylinder', 0.0):.3f}"
        p_box = f"{probs.get('rectangular_box', 0.0):.3f}"
        p_tri = f"{probs.get('triangular_prism', 0.0):.3f}"
        conf = f"{res['confidence']:.3f}"
        cls_name = res["predicted_class"] or "unknown"
        t_ms = f"{res['inference_time_ms']:.1f}"

        lines.append(
            f"{img_name:<40} | {cls_name:<18} | {conf:<6} | {p_cyl:<8} | {p_box:<8} | {p_tri:<9} | {t_ms:<8}"
        )

    lines.append(sep)
    return "\n".join(lines)


def main() -> int:
    args = parse_args()
    log_level = logging.DEBUG if args.verbose else logging.INFO
    logging.basicConfig(level=log_level, format="%(levelname)s: %(message)s")

    try:
        classifier = ShapeClassifier(
            checkpoint_path=args.checkpoint,
            device=args.device,
        )
    except Exception as exc:
        print(f"Error loading model: {exc}", file=sys.stderr)
        return 1

    use_letterbox = not args.no_letterbox

    if args.image:
        results = [classifier.predict_image(args.image, use_letterbox=use_letterbox)]
    else:
        try:
            results = classifier.predict_directory(
                args.input_dir,
                recursive=args.recursive,
                use_letterbox=use_letterbox,
            )
        except Exception as exc:
            print(f"Error scanning directory: {exc}", file=sys.stderr)
            return 1

    if not results:
        print("No images found to process.")
        return 0

    print("\n=== SLAM_KLTN Shape Classification Results ===")
    print(format_table(results))

    total = len(results)
    successful = sum(1 for r in results if r["success"])
    avg_time = sum(r["inference_time_ms"] for r in results) / total if total > 0 else 0.0
    print(f"\nTotal: {total} | Succeeded: {successful} | Failed: {total - successful} | Avg time: {avg_time:.1f}ms")

    if args.output_json:
        out_path = Path(args.output_json)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(results, f, indent=2)
        print(f"Saved results to: {out_path.resolve()}")

    return 0 if successful == total else 2


if __name__ == "__main__":
    sys.exit(main())
