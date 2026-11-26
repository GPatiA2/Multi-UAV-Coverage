"""Click anywhere on the figure to place red marks.

Controls
--------
  Left-click  — place a red mark
  Right-click — remove the last mark (undo)
  C           — clear all marks
  Q / Esc     — quit and print all positions
"""
import sys
import cv2
import numpy as np
from pathlib import Path

IMG_PATH = Path(sys.argv[1]) if len(sys.argv) > 1 else Path('hw_traj_panel_failure.png')

original = cv2.imread(str(IMG_PATH))
if original is None:
    sys.exit(f'Could not load {IMG_PATH}')

marks = []   # list of (x, y) in image pixel coords

RADIUS   = 8
COLOR    = (0, 0, 255)   # red in BGR
THICKNESS = -1            # filled circle

def redraw(base, pts):
    img = base.copy()
    for i, (x, y) in enumerate(pts):
        cv2.circle(img, (x, y), RADIUS, COLOR, THICKNESS)
        cv2.circle(img, (x, y), RADIUS, (255, 255, 255), 1)   # white outline
        cv2.putText(img, str(i + 1), (x + RADIUS + 2, y + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    return img

def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        marks.append((x, y))
        print(f'[mark {len(marks)}]  pixel=({x}, {y})')
        cv2.imshow(WIN, redraw(original, marks))
    elif event == cv2.EVENT_RBUTTONDOWN:
        if marks:
            removed = marks.pop()
            print(f'[undo]  removed ({removed[0]}, {removed[1]})')
            cv2.imshow(WIN, redraw(original, marks))

WIN = f'Mark positions — {IMG_PATH.name}  (LClick=add  RClick=undo  C=clear  Q=quit)'
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
h, w = original.shape[:2]
cv2.resizeWindow(WIN, min(w, 1200), min(h, 900))
cv2.setMouseCallback(WIN, on_mouse)
cv2.imshow(WIN, original)

while True:
    key = cv2.waitKey(50) & 0xFF
    if key in (ord('q'), ord('Q'), 27):
        break
    if key in (ord('c'), ord('C')):
        marks.clear()
        print('[clear]  all marks removed')
        cv2.imshow(WIN, redraw(original, marks))

cv2.destroyAllWindows()

print(f'\n>>> {len(marks)} mark(s) placed:')
for i, (x, y) in enumerate(marks):
    print(f'  [{i+1}]  pixel ({x:4d}, {y:4d})')
