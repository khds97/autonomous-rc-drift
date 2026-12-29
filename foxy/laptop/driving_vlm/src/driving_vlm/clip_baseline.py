"""Optional CPU zero-shot CLIP image/text similarity baseline."""

import argparse
import csv
import json
import os


DEFAULT_PROMPTS = [
    "A remote control car is driving normally on the track.",
    "A remote control car is understeering and turning less than expected.",
    "A remote control car is oversteering with excessive yaw rotation.",
    "A remote control car is spinning and has lost directional control.",
    "A remote control car is colliding with an obstacle.",
    "A remote control car is leaving the track.",
]


def run_clip(image_paths, output_csv, model_name="openai/clip-vit-base-patch32", prompts=None):
    try:
        import torch
        from PIL import Image
        from transformers import CLIPModel, CLIPProcessor
    except ImportError as exc:
        raise RuntimeError("Install optional CLIP dependencies: pip install -e '.[clip]'") from exc
    prompts = prompts or DEFAULT_PROMPTS
    processor = CLIPProcessor.from_pretrained(model_name)
    model = CLIPModel.from_pretrained(model_name)
    model.eval()
    rows = []
    for image_path in image_paths:
        image = Image.open(image_path).convert("RGB")
        inputs = processor(text=prompts, images=image, return_tensors="pt", padding=True)
        with torch.no_grad():
            outputs = model(**inputs)
            scores = outputs.logits_per_image.softmax(dim=1)[0].tolist()
        best = max(range(len(scores)), key=lambda index: scores[index])
        row = {"image": image_path, "predicted_prompt": prompts[best]}
        row.update({"score_{}".format(index): float(value) for index, value in enumerate(scores)})
        rows.append(row)
    os.makedirs(os.path.dirname(os.path.abspath(output_csv)), exist_ok=True)
    with open(output_csv, "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()) if rows else ["image", "predicted_prompt"])
        writer.writeheader()
        writer.writerows(rows)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", nargs="+", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--model", default="openai/clip-vit-base-patch32")
    args = parser.parse_args()
    rows = run_clip(args.images, args.output, args.model)
    print(json.dumps({"images": len(rows), "output": args.output}, indent=2))


if __name__ == "__main__":
    main()
