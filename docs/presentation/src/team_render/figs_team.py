"""팀 발표용 그림: 로봇 이름표, Nav2 지도. 인자: 출력 폴더, 지도 pgm, 지도 yaml."""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
import yaml

out, pgm, ymlf = sys.argv[1:4]
here = '/mnt/c/Users/cwq83/AppData/Local/Temp/claude/s/549141306347/scratchpad/render'
font_manager.fontManager.addfont('/mnt/c/Windows/Fonts/malgun.ttf')
font_manager.fontManager.addfont('/mnt/c/Windows/Fonts/malgunbd.ttf')
plt.rcParams['font.family'] = 'Malgun Gothic'
INK, GRAY, BRAND, RED = '#1A1A1A', '#6B6B6B', '#0B5394', '#C00000'

# 1 로봇 이름표 ------------------------------------------------------------
im = plt.imread(f'{here}/hero.png')[130:1090, 330:1400]
plt.imsave(f'{out}/team_robot_plain.png', plt.imread(f'{here}/hero.png')[150:1070, 400:1300])
fig, ax = plt.subplots(figsize=(10.7, 9.6), dpi=150)
ax.imshow(im)
ax.axis('off')
oy, ox = 130, 330
labels = [  # (글, 가리키는 점 x, y (원본 px), 글 위치 x, y)
    ('깊이 카메라', 935, 292, 1130, 210),
    ('로봇팔 (DOFBOT, 5관절)', 870, 470, 1110, 430),
    ('라이다 (주변 벽 감지)', 790, 730, 420, 600),
    ('차동 바퀴 (앞뒤, 제자리 회전)', 1110, 790, 1050, 1000),
    ('부품 4종', 560, 960, 340, 1060),
]
for t, px, py, tx, ty in labels:
    ax.annotate(t, xy=(px - ox, py - oy), xytext=(tx - ox, ty - oy), fontsize=17, color=INK,
                fontweight='bold', ha='left', va='center',
                arrowprops=dict(arrowstyle='-', color=INK, lw=1.2, shrinkA=4, shrinkB=2))
plt.subplots_adjust(0, 0, 1, 1)
fig.savefig(f'{out}/team_robot.png', facecolor='white')
plt.close(fig)

# 2 부품 4종 (잘라내기만) --------------------------------------------------
pim = plt.imread(f'{here}/parts_keep.png')[200:560, 120:1300]
fig, ax = plt.subplots(figsize=(11.8, 3.6), dpi=150)
ax.imshow(pim)
ax.axis('off')
for t, x in [('bolt', 160), ('hex_nut', 440), ('pin', 725), ('block', 1010)]:
    ax.text(x, 345, t, fontsize=18, color=INK, ha='center', va='bottom', fontweight='bold')
plt.subplots_adjust(0, 0, 1, 1)
fig.savefig(f'{out}/team_parts.png', facecolor='white')
plt.close(fig)

# 3 Nav2 지도 ---------------------------------------------------------------
meta = yaml.safe_load(open(ymlf))
res = meta['resolution']
x0, y0 = meta['origin'][:2]
raw = open(pgm, 'rb').read()
# P5 헤더 읽기
parts, i = [], 0
while len(parts) < 4:
    while raw[i:i + 1].isspace():
        i += 1
    if raw[i:i + 1] == b'#':
        while raw[i:i + 1] != b'\n':
            i += 1
        continue
    j = i
    while not raw[j:j + 1].isspace():
        j += 1
    parts.append(raw[i:j])
    i = j
w, h = int(parts[1]), int(parts[2])
img = np.frombuffer(raw[i + 1:i + 1 + w * h], np.uint8).reshape(h, w)
ext = [x0, x0 + w * res, y0, y0 + h * res]
fig, ax = plt.subplots(figsize=(7.5, 7.5), dpi=150)
show = np.where(img < 100, 0.15, np.where(img > 250, 1.0, 0.82))
ax.imshow(show, cmap='gray', vmin=0, vmax=1, extent=ext, interpolation='nearest')
ax.plot(0, 0, 'o', color=BRAND, ms=13)
ax.annotate('출발', (0, 0), (0.15, -0.35), fontsize=17, color=BRAND, fontweight='bold')
ax.plot([0.8, 0.8, 0.8, 0.8], [0, -0.12, 0.12, 0.24], 's', color=RED, ms=7)
ax.annotate('부품 4개', (0.8, 0.06), (0.98, -0.02), fontsize=17, color=RED, fontweight='bold')
ax.annotate('', xy=(0.38, 0.0), xytext=(0.05, 0.0),
            arrowprops=dict(arrowstyle='->', color=BRAND, lw=2.2))
ax.set_xticks([])
ax.set_yticks([])
for s in ax.spines.values():
    s.set_visible(False)
plt.subplots_adjust(0, 0, 1, 1)
fig.savefig(f'{out}/team_map.png', facecolor='white')
plt.close(fig)
print('ok', w, h, res, x0, y0)

