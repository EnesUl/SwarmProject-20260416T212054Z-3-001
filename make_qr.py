import qrcode
import os

BASE = "/home/aylin/SwarmProject-20260416T212054Z-3-001/qr"

payloads = {
    1: '{"id":1,"n":4,"f":"OKBASI","g":6,"alt":5,"w":3}',
    2: '{"id":2,"n":3,"f":"CIZGI","g":5}',
    3: '{"id":3,"n":5,"sep":1,"d":2,"c":"kirmizi","w":5}',
    4: '{"id":4,"n":2,"p":-15,"r":0}',
    5: '{"id":5,"n":6,"f":"V","g":5}',
    6: '{"id":6,"n":0,"alt":15}'
}

for i, payload in payloads.items():
    out_path = os.path.join(BASE, f"qr_marker_{i}", "materials", "textures", f"qr_{i}.png")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    qr = qrcode.QRCode(
        version=None,
        error_correction=qrcode.constants.ERROR_CORRECT_M,
        box_size=18,
        border=4
    )
    qr.add_data(payload)
    qr.make(fit=True)

    img = qr.make_image(fill_color="black", back_color="white").convert("RGB")
    img = img.resize((1024, 1024))
    img.save(out_path)

    print("Yazildi:", out_path, "->", payload)