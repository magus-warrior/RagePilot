"""Display metadata shared by the Pi and the offline dashboard simulator."""

SHA = 'a39c8476d10c242298d6a8654cb29937a9cc3c062358f4d96367689df23d1796'
FP16_SHA = '35097869516ae7fdafe7ad79d4c19f28ca29053dd282a771b65646ccb160ece5'
REVISION = 'yolox-s-onnx:' + SHA
FAST_REVISION = 'yolox-s-ncnn-fp16:' + FP16_SHA
RK_SHA = 'fb8c1c8a7f97bf0d0feac8ec09ce1d49ac6461dd663fb39403294f943bc1877c'
RK_REVISION = 'yolox-s-rk3588-int8:' + RK_SHA
BACKENDS = {'cpu': FAST_REVISION, 'int8': RK_REVISION}
AGE_NS = 250_000_000


def letterbox(w, h):
    scale = 640 / max(w, h)
    rw, rh = round(w * scale), round(h * scale)
    x, y = (640 - rw) // 2, (640 - rh) // 2
    return (rw, rh), (x, y, 640 - rw - x, 640 - rh - y)
