"""Average rsl_rl checkpoint actor/normalizer weights (Stochastic Weight Averaging) cleanly."""
import argparse
from pathlib import Path
import torch

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("ckpts", nargs="+", type=Path)
    args = ap.parse_args()

    base = torch.load(args.ckpts[-1], map_location="cpu", weights_only=False)
    sds = [torch.load(p, map_location="cpu", weights_only=False)["actor_state_dict"] for p in args.ckpts]
    avg_sd = {}
    for k, v in sds[-1].items():
        if torch.is_floating_point(v):
            avg_sd[k] = sum(sd[k].float() for sd in sds) / len(sds)
            avg_sd[k] = avg_sd[k].to(v.dtype)
        else:
            avg_sd[k] = v.clone()
    base["actor_state_dict"] = avg_sd
    torch.save(base, args.out)
    print(f"Saved SWA of {len(sds)} checkpoints -> {args.out}")

if __name__ == "__main__":
    main()
