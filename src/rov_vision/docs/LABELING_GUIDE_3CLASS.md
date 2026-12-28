# Labeling Guide: 3 Classes (Leak, Crack, Pipe)

## Class ids (must be exactly these)
| id | Class | Draw a box around… |
|---|---|---|
| 0 | **Leak** | the wet area / drip / water spray coming from the pipe |
| 1 | **Crack** | the crack line (or your marker "crack"), box tight around the whole line |
| 2 | **Pipe** | **the WHOLE visible pipe**, in every photo where a pipe is visible |

## Why "Pipe"?
On the Pi, a crack or leak is **only accepted if it lies on a detected pipe** (the "pipe gate"). Hands, keyboards, boards, clothes and walls are then ignored automatically. The dashboard shows:
- 🔴 **DEFECT**: a crack or leak on the pipe
- 🟢 **PIPE NORMAL**: a pipe, no defect
- ⚪ **NO PIPE**: no pipe in view

## Rules
1. **Every photo with a pipe gets one Pipe box** around the whole pipe (crack and leak boxes go *inside* it).
2. Box **every** crack and leak you can see.
3. Photos with **no pipe** (hands, room, keyboard…): leave the label file **empty**. 🚫 photos are added automatically.
4. Variety: different distances (0.3–1 m), angles, lighting, backgrounds, held in a hand and lying on a table.
5. Minimum **150 photos**; 300+ is better. About 60% with a crack or leak, 25% pipe only, 15% no pipe.

## Fast way: auto-box the pipe first
```powershell
cd d:\GRAD\Result_AI\deploy
..\.venv311\python.exe autolabel_pipe.py          # writes a Pipe box for every photo (green pipe colour + AI)
```
Then open labelImg, **check or fix the Pipe boxes, and add Crack and Leak boxes**.

## Tool: labelImg (free, offline)
```powershell
..\.venv311\python.exe -m pip install labelImg
..\.venv311\Scripts\labelImg.exe captures_labeled\images captures_labeled\classes.txt captures_labeled\labels
```
In labelImg: switch the format to **YOLO** (left button), press `W` to draw a box, pick the class, `Ctrl+S` to save, `D` for the next image.

## Then train and install
```powershell
..\.venv311\python.exe train_3class.py     # about 20–40 min on the laptop GPU
UPDATE_PI.bat                              # while connected to PipeROV
```
