"""zone2_predict.py —— 用 .pt 在 PC 上对板子拍的 /z*.jpg 做 YOLO 推理。

板子只负责拍照存卡（zone2_detect.cpp），推理在电脑上跑：
    把 SD 卡插读卡器，或把 /z00000.jpg 拷出来，然后：

    D:\\robot_vision\\.venv\\Scripts\\python.exe zone2_predict.py z00000.jpg
    D:\\robot_vision\\.venv\\Scripts\\python.exe zone2_predict.py E:\\        # 取最新的 z*.jpg
    ... --model weight\\zone2_i128_best.pt --conf 0.35 --save pred.jpg

预处理说明：ultralytics 的 predict(imgsz=128) 内部就是 letterbox 到 128×128、
灰色 114 填充、等比缩放——和训练时/板端固件完全一致，所以分数可以直接对比。
"""

import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PT = os.path.join(HERE, "weight", "zone2_i128_best.pt")
MID = 160            # 画面中线：蓝框中心 x 小于它算在左侧


def pick_image(path):
    """给文件就用它；给目录就取里面最新的 z*.jpg。"""
    if os.path.isdir(path):
        cands = glob.glob(os.path.join(path, "z*.jpg"))
        if not cands:
            sys.exit(f"{path} 里没有 z*.jpg")
        return max(cands, key=os.path.getmtime)
    return path


def move_side(center_x, width):
    """和固件 Move.cpp 同样的判左右逻辑。"""
    if center_x < 0:
        return "None"
    return "Blue_L" if center_x < width / 2 else "Blue_R"


def main():
    ap = argparse.ArgumentParser(description="对板子拍的照片跑 .pt 推理")
    ap.add_argument("image", help="图片路径，或装着 z*.jpg 的目录")
    ap.add_argument("--model", default=DEFAULT_PT)
    ap.add_argument("--imgsz", type=int, default=128)
    ap.add_argument("--conf", type=float, default=0.35)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--save", default="", help="把画好框的图另存到这里")
    args = ap.parse_args()

    from ultralytics import YOLO

    img = pick_image(args.image)
    model = YOLO(args.model)
    print(f"模型 : {args.model}")
    print(f"图片 : {img}")

    r = model.predict(img, imgsz=args.imgsz, conf=args.conf, iou=args.iou,
                      verbose=False)[0]
    w = r.orig_shape[1]
    print(f"尺寸 : {r.orig_shape[1]}×{r.orig_shape[0]}   中线 x={w // 2}")

    blue_x = -1
    if len(r.boxes) == 0:
        print("检出 : 无")
    for b in r.boxes:
        cls = r.names[int(b.cls)]
        x0, y0, x1, y1 = (float(v) for v in b.xyxy[0])
        cx = (x0 + x1) / 2
        print(f"检出 : {cls:<10} conf={float(b.conf):.3f} "
              f"框=({x0:.0f},{y0:.0f})-({x1:.0f},{y1:.0f}) 中心x={cx:.0f}")
        if cls == "blue_zone":
            blue_x = cx

    side = move_side(blue_x, w)
    print(f"判定 : {side}" + ("" if blue_x < 0 else f"  （蓝框中心 {blue_x:.0f} / 中线 {w / 2:.0f}）"))

    if args.save:
        r.save(args.save)
        print(f"存图 : {args.save}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
