"""SegFormer (ADE20K) floor probability. torch and transformers are imported only in load()."""
import numpy as np

MODEL = "nvidia/segformer-b0-finetuned-ade-512-512"
FLOOR_NAMES = {"floor", "rug"}
MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)


class FloorModel:
    device = None

    def load(self):
        import torch
        from transformers import SegformerForSemanticSegmentation
        self.torch = torch
        self.device = "cuda" if torch.cuda.is_available() else "cpu"
        self.net = SegformerForSemanticSegmentation.from_pretrained(MODEL).to(self.device).eval()
        self.ids = [int(i) for i, name in self.net.config.id2label.items()
                    if name.split(",")[0].split(";")[0].strip() in FLOOR_NAMES]
        if not self.ids:
            raise RuntimeError("the model has no floor class")

    def __call__(self, bgr):
        import cv2
        x = cv2.resize(bgr, (512, 512))[:, :, ::-1].astype(np.float32) / 255
        x = ((x - MEAN) / STD).transpose(2, 0, 1)[None].copy()
        with self.torch.no_grad():
            p = self.net(pixel_values=self.torch.from_numpy(x).to(self.device)).logits.softmax(1)
            p = p[:, self.ids].sum(1)[0].cpu().numpy()
        return cv2.resize(p, (bgr.shape[1], bgr.shape[0]))
