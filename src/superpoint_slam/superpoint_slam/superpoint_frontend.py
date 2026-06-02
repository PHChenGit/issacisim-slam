"""
SuperPoint + LightGlue front-end.

Thin PyTorch wrapper around the `cvg/lightglue` package that:
  - extracts SuperPoint keypoints + descriptors from an image, and
  - matches two feature sets with LightGlue.

The rest of the pipeline is plain NumPy / OpenCV, so this module is the only
piece that touches torch / the GPU. Keypoints are returned in *original* image
pixel coordinates (the extractor rescales internally), so the camera intrinsics
stay valid without any resize bookkeeping.
"""
from __future__ import annotations

import numpy as np
import torch

from lightglue import LightGlue, SuperPoint
from lightglue.utils import rbd


class SuperPointFrontend:
    """SuperPoint extractor + LightGlue matcher held on a single device."""

    def __init__(self, max_keypoints: int = 1024, device: str | None = None):
        if device is None:
            device = "cuda" if torch.cuda.is_available() else "cpu"
        self.device = torch.device(device)

        # eval() + no_grad everywhere: this is inference only.
        self.extractor = (
            SuperPoint(max_num_keypoints=max_keypoints).eval().to(self.device)
        )
        self.matcher = LightGlue(features="superpoint").eval().to(self.device)

    # ------------------------------------------------------------------
    @torch.no_grad()
    def extract(self, image_rgb: np.ndarray) -> dict:
        """Extract features from an HxWx3 uint8 RGB image.

        Returns the raw (batched, B=1) LightGlue feature dict so it can be fed
        straight back into ``match`` -- including across frames for temporal
        tracking. Do not squeeze it here; ``match`` handles that on copies.
        """
        tensor = (
            torch.from_numpy(np.ascontiguousarray(image_rgb))
            .permute(2, 0, 1)
            .float()
            .div_(255.0)
            .to(self.device)
        )
        # resize=None -> keep native resolution so intrinsics are unchanged.
        return self.extractor.extract(tensor, resize=None)

    # ------------------------------------------------------------------
    @torch.no_grad()
    def match(self, feats0: dict, feats1: dict):
        """Match two batched feature dicts.

        Returns
        -------
        kpts0, kpts1 : (N0,2), (N1,2) float32 ndarrays
            All keypoints of each image, in pixel coordinates.
        matches : (K,2) int ndarray
            Index pairs (i into kpts0, j into kpts1).
        scores : (K,) float32 ndarray
            LightGlue confidence per match.
        """
        out = self.matcher({"image0": feats0, "image1": feats1})
        f0, f1, m = (rbd(x) for x in (feats0, feats1, out))

        kpts0 = f0["keypoints"].cpu().numpy()
        kpts1 = f1["keypoints"].cpu().numpy()
        matches = m["matches"].cpu().numpy()
        scores = m["scores"].cpu().numpy()
        return kpts0, kpts1, matches, scores
