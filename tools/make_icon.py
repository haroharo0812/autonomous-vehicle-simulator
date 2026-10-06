"""アプリのアイコン(app.ico)を生成する。ドローン(Quad X)とラジコンカーを単純な図形で描くだけの軽量なもの。"""
from PIL import Image, ImageDraw

S = 256
img = Image.new("RGBA", (S, S), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
d.rounded_rectangle([8, 8, S - 8, S - 8], radius=44, fill=(24, 58, 112, 255))
# ドローン(上)
cx, cy, arm = 128, 92, 62
for dx, dy in [(-1, -1), (1, 1), (-1, 1), (1, -1)]:
    d.line([cx, cy, cx + dx * arm * 0.72, cy + dy * arm * 0.72], fill=(220, 230, 245, 255), width=12)
for i, (dx, dy) in enumerate([(1, -1), (-1, 1), (-1, -1), (1, 1)]):
    x, y = cx + dx * arm * 0.72, cy + dy * arm * 0.72
    col = (90, 170, 255, 255) if i < 2 else (255, 170, 70, 255)
    d.ellipse([x - 26, y - 26, x + 26, y + 26], fill=col + (0,) if False else col, outline=(255, 255, 255, 255), width=4)
d.ellipse([cx - 20, cy - 20, cx + 20, cy + 20], fill=(255, 255, 255, 255))
# ラジコンカー(下)
d.rounded_rectangle([58, 172, 198, 214], radius=12, fill=(40, 190, 110, 255))
d.rounded_rectangle([92, 156, 160, 180], radius=8, fill=(40, 190, 110, 255))
for x in (84, 172):
    d.ellipse([x - 17, 196, x + 17, 230], fill=(30, 30, 30, 255), outline=(200, 200, 200, 255), width=3)
img.save("src/AutoSim.App/app.ico", sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
img.save("docs/icon.png") if __import__("os").path.isdir("docs") else None
print("ok")
