# 手首のカメラのライブ映像：runs/live3/latest.jpg に上書きし続ける。
# 制御プログラム（smart6.py）が動いている間は板に同時に問い合わせない（Xinu の HTTP は 1 本ずつ）→ その回の wrist.jpg を写す
import sys, os, time, shutil, subprocess
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(1, '/Users/kodamay/dofbot_pi5')
import numpy as np, wrist
from PIL import Image
D = os.path.dirname(os.path.abspath(__file__)); OUT = D + '/runs/live3/latest.jpg'; TMP = OUT + '.tmp.jpg'
while True:
    busy = subprocess.run(['pgrep', '-f', 'smart6.py'], capture_output=True).returncode == 0
    try:
        if busy:
            src = D + '/runs/current/wrist.jpg'
            if os.path.exists(src): shutil.copyfile(src, TMP); os.replace(TMP, OUT)
            time.sleep(.3); continue
        img = wrist.shot()
        if img is not None:
            Image.fromarray(img.astype(np.uint8)).resize((480, 360), Image.BILINEAR).save(TMP, quality=88); os.replace(TMP, OUT)
    except Exception as e:
        time.sleep(1)
    time.sleep(.15)
