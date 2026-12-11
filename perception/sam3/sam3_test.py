import torch
from PIL import Image
from sam3.model_builder import build_sam3_image_model
from sam3.model.sam3_image_processor import Sam3Processor

model = build_sam3_image_model()
processor = Sam3Processor(model)

image = Image.open("screwdriver.jpg").convert("RGB")

with torch.autocast("cuda", dtype=torch.bfloat16):
    state = processor.set_image(image)
    output = processor.set_text_prompt(state=state, prompt="screwdriver")

masks, boxes, scores = output["masks"], output["boxes"], output["scores"]
print("objects found:", len(masks))
print("scores:", scores)


mask = masks[0].squeeze().cpu().numpy()
print("mask shape:", mask.shape, "object pixels:", int(mask.sum()))

overlay = (image.resize(mask.shape[::-1]).copy())
import numpy as np
arr = np.array(overlay)
arr[mask > 0.5] = [255, 0, 0]
Image.fromarray(arr).save("mask_overlay.png")
print("saved mask_overlay.png")