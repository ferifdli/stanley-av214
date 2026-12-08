"""Bagi dataset berlabel (format YOLO) menjadi train/val dan buat data.yaml.
Dipakai jika melabel dengan labelImg / X-AnyLabeling / Label Studio (export YOLO).
Tidak perlu jika memakai Roboflow (Roboflow sudah membagi otomatis).

python3 split_dataset.py --src dataset/labeled --classes stop obstacle person --val 0.2
  dataset/labeled/  berisi pasangan  xxx.jpg + xxx.txt
Hasil: dataset/yolo/{images,labels}/{train,val} + dataset/yolo/data.yaml
"""
import argparse
import glob
import os
import random
import shutil

from common import path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default="dataset/labeled")
    ap.add_argument("--out", default="dataset/yolo")
    ap.add_argument("--classes", nargs="+", required=True, help="urutan HARUS sama dengan classes.txt saat melabel")
    ap.add_argument("--val", type=float, default=0.2)
    args = ap.parse_args()
    src, out = path(args.src), path(args.out)
    imgs = sorted(glob.glob(os.path.join(src, "*.jpg")) + glob.glob(os.path.join(src, "*.png")))
    pairs = [(i, os.path.splitext(i)[0] + ".txt") for i in imgs]
    pairs = [p for p in pairs if os.path.exists(p[1])]
    random.seed(0)
    random.shuffle(pairs)
    nval = max(1, int(len(pairs) * args.val))
    for split, items in (("val", pairs[:nval]), ("train", pairs[nval:])):
        for sub in ("images", "labels"):
            os.makedirs(os.path.join(out, sub, split), exist_ok=True)
        for im, lb in items:
            shutil.copy(im, os.path.join(out, "images", split))
            shutil.copy(lb, os.path.join(out, "labels", split))
    with open(os.path.join(out, "data.yaml"), "w") as f:
        f.write(f"path: {out}\ntrain: images/train\nval: images/val\nnames:\n")
        for i, c in enumerate(args.classes):
            f.write(f"  {i}: {c}\n")
    print(f"{len(pairs)} gambar berlabel -> train {len(pairs)-nval}, val {nval}. data.yaml di {out}")


if __name__ == "__main__":
    main()
