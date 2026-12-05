# Ported from so101-amp (github.com/AtharvaBhorpe/so101-amp, Apache-2.0, Copyright 2026 Atharva Bhorpe).
"""SAM 3 on the GPU: every object a text prompt names (`segment_text`, for perception), or the one under a pixel
(`segment_point`, for the agent's segment()). Each model is loaded on first use and kept; both return None when torch,
a GPU or the weights are missing, and callers fall back to colour."""

import numpy as np

_state = {}


def segment_point(img_bgr: np.ndarray, u: float, v: float, min_score: float = 0.6):
    """The mask (bool, image size) of the object under pixel (u, v) and SAM's own score for it, or None."""
    try:
        import torch
        from transformers import Sam3TrackerModel, Sam3TrackerProcessor

        if "model" not in _state:
            if not torch.cuda.is_available():
                return None
            _state["proc"] = Sam3TrackerProcessor.from_pretrained("facebook/sam3")
            _state["model"] = Sam3TrackerModel.from_pretrained("facebook/sam3", torch_dtype=torch.float16).to("cuda").eval()
        proc, model = _state["proc"], _state["model"]
        inp = proc(images=img_bgr[..., ::-1].copy(), input_points=[[[[float(u), float(v)]]]], input_labels=[[[1]]], return_tensors="pt").to("cuda", torch.float16)
        with torch.no_grad():
            out = model(**inp)
        masks = proc.post_process_masks(out.pred_masks.float().cpu(), inp["original_sizes"])[0][0].numpy().astype(bool)
        scores = out.iou_scores.float().cpu().numpy().reshape(-1)
    except Exception as e:  # no GPU, no weights, out of memory: colour segmentation still works
        if not _state.get("warned"):
            _state["warned"] = True
            print(f"SAM3 is not available ({type(e).__name__}: {e}); using colour segmentation")
        return None
    i = int(np.argmax(scores))
    return (masks[i], float(scores[i])) if scores[i] >= min_score else None


def segment_text(img_bgr: np.ndarray, prompts, threshold: float = 0.4):
    """[(mask, score, prompt)] of every object any prompt names ("cube", "box"...), or None. A mask found by two prompts is
    kept once. Its outline takes in an object's every face, where colour keeps only the coloured ones."""
    try:
        import torch
        from transformers import Sam3Model, Sam3Processor

        if "text_model" not in _state:
            if not torch.cuda.is_available():
                return None
            _state["text_proc"] = Sam3Processor.from_pretrained("facebook/sam3")
            _state["text_model"] = Sam3Model.from_pretrained("facebook/sam3", torch_dtype=torch.float16).to("cuda").eval()
        proc, model = _state["text_proc"], _state["text_model"]
        rgb, out = img_bgr[..., ::-1].copy(), []
        for prompt in prompts:
            inp = proc(images=rgb, text=prompt, return_tensors="pt").to("cuda", torch.float16)
            with torch.no_grad():
                r = proc.post_process_instance_segmentation(model(**inp), threshold=threshold, mask_threshold=0.5,
                                                            target_sizes=inp["original_sizes"].tolist())[0]
            for m, s in zip(r["masks"], r["scores"]):
                m = m.cpu().numpy().astype(bool)
                if not any((m & k).sum() > 0.5 * min(m.sum(), k.sum()) for k, _, _ in out):
                    out.append((m, float(s), prompt))
        return out
    except Exception as e:
        if not _state.get("text_warned"):
            _state["text_warned"] = True
            print(f"SAM3 is not available ({type(e).__name__}: {e}); perception uses colour and depth")
        return None
