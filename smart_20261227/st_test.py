import sys, time, urllib.request
sys.path.insert(0, '.')
import stereo, wrist
from PIL import Image
def mv(p, ms=2200):
    urllib.request.urlopen('http://192.168.3.101/arm/pose/' + '/'.join(map(str, [round(x) for x in p])) + f'/{ms}', timeout=10).read(); time.sleep(ms/1000+.4)
def two(r):
    sA = stereo.look_at(r, .14)
    for d in (.22, .20, .18, .16):
        sB = stereo.look_at(r, d)
        if sB: return sA, sB, d
for b, r in [tuple(map(float, a.split(','))) for a in sys.argv[1:]]:
    sA, sB, d = two(r); sA = [round(x) for x in sA]; sB = [round(x) for x in sB]
    mv([b, *sA, 90, 30]); A = wrist.shot(); mv([b, *sB, 90, 30]); B = wrist.shot()
    h, ncc, sd = stereo.height(A, sA, B, sB, b)
    print(b, r, 'dB', d, 'height', h, 'ncc', round(ncc, 2), 'texture', round(sd, 1), flush=True)
    Image.fromarray(A.astype('uint8')).save(f'st_{int(b)}_{r}_A.png'); Image.fromarray(B.astype('uint8')).save(f'st_{int(b)}_{r}_B.png')
mv([90, 80, 50, 50, 90, 30], 3000)
